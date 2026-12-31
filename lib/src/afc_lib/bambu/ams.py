# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# AFC unit for a stock Bambu Lab AMS on a BridgeBox.


from __future__ import annotations

import traceback
from configparser import Error as error
import hashlib
import json
import os
import re
import struct
import time
import zlib
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Set, Tuple

if TYPE_CHECKING:
    from afc_lib.bambu.spoolman import BambuSpoolman
    from afc_lib.utils import AFCGcmd

# Transport lives in afc_lib.bambu.protocol so it can be tested without a printer.
UF2_BLOCK        = 512
UF2_MAGIC0       = 0x0A324655        # "UF2\n"
UF2_MAGIC1       = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30
UF2_FLAG_NOT_MAIN = 0x00000001       # "not a main flash block": skip it
UF2_FLAG_FAMILY  = 0x00002000
#: Family ids, verbatim from pico-sdk boot/uf2.h.
UF2_FAMILY_RP2040    = 0xE48BFF56
UF2_FAMILY_ABSOLUTE  = 0xE48BFF57
UF2_FAMILY_DATA      = 0xE48BFF58
UF2_FAMILY_RP2350_S  = 0xE48BFF59
UF2_FAMILY_RP2350_RV = 0xE48BFF5A
UF2_FAMILY_RP2350_NS = 0xE48BFF5B
#: family -> the chip it can only run on.
UF2_FAMILY_CHIP = {
    UF2_FAMILY_RP2040:    "RP2040",
    UF2_FAMILY_RP2350_S:  "RP2350",
    UF2_FAMILY_RP2350_RV: "RP2350",
    UF2_FAMILY_RP2350_NS: "RP2350",
}
RP2040_FLASH_BASE = 0x10000000
# Only to refuse a no_flash image by name.
SRAM_BASE = 0x20000000
# The largest hole uf2_to_image will fill rather than refuse.
FW_MAX_GAP = 64 * 1024


#: ESP-IDF app image: magic in byte 0, chip id (esp_chip_id_t) at byte 12.
ESP_IMAGE_MAGIC = 0xE9
ESP_CHIP_IDS = {5: "ESP32C3", 9: "ESP32S3"}


def firmware_image(blob: bytes) -> Tuple[bytes, Optional[str]]:
    """
    The bytes to send to a bridge, and the chip they are for.

    :param blob: The whole file
    :return tuple: The image, and its chip (None when the file does not say)
    """
    if (len(blob) >= 24
        and blob[0] == ESP_IMAGE_MAGIC):
        chip_id = struct.unpack_from("<H", blob, 12)[0]
        chip = ESP_CHIP_IDS.get(chip_id)
        if chip is None:
            error_str = f"an ESP image for chip id {chip_id}, which no BridgeBox uses"
            raise ValueError(error_str)
        return blob, chip
    if not blob.startswith(struct.pack("<I", UF2_MAGIC0)):
        error_str = "the file is not a BridgeBox firmware image; download it again"
        raise ValueError(error_str)
    return uf2_to_image(blob)


def manifest_commands(path: str, image: bytes) -> List[dict]:
    """
    The commands that hand a firmware image's signed manifest to the BridgeBox.

    :param path: The manifest's path
    :param image: The image as it is sent
    :return List[dict]: The digest's command, then the signature's
    """
    name = os.path.basename(path)
    if not os.path.isfile(path):
        error_str = (f"{name} is not beside the image. The BridgeBox takes only a signed image, "
                     f"so upload both files")
        raise ValueError(error_str)
    try:
        with open(path) as fh:
            man = json.load(fh)
        digest = man["sha512"]
        signature = {"cmd": "fwsig", "ver": int(man["ver"]), "hex": man["sig"]}
        if man.get("flags"):
            signature["flags"] = int(man["flags"])
    except (KeyError, TypeError, ValueError):
        error_str = f"{name} is damaged; upload it again"
        raise ValueError(error_str)
    if digest != hashlib.sha512(image).hexdigest():
        error_str = f"{name} belongs to another image; upload both files of one version"
        raise ValueError(error_str)
    return [{"cmd": "fwsha", "hex": digest}, signature]


def uf2_to_image(blob: bytes) -> Tuple[bytes, Optional[str]]:
    """
    Flatten a UF2 into the contiguous image the bridge's flash writer wants.

    :param blob: The whole .uf2 file
    :return tuple: The image, starting at the first byte of flash, and the chip the image targets
    (None when no block names one)
    """
    if (len(blob) < UF2_BLOCK
        or len(blob) % UF2_BLOCK):
        error_str = f"not a UF2: {len(blob)} bytes is not whole 512-byte blocks"
        raise ValueError(error_str)
    out = bytearray()
    want = None
    chips = set()
    for off in range(0, len(blob), UF2_BLOCK):
        b = blob[off:off + UF2_BLOCK]
        m0, m1, flags, addr, size, blkno, _n, fam = struct.unpack("<8I", b[:32])
        if (m0 != UF2_MAGIC0
            or m1 != UF2_MAGIC1
            or struct.unpack("<I", b[-4:])[0] != UF2_MAGIC_END):
            error_str = f"block {off // UF2_BLOCK} has no UF2 magic -- is this really a .uf2?"
            raise ValueError(error_str)
        if flags & UF2_FLAG_NOT_MAIN:
            continue                     # metadata, not flash content
        if flags & UF2_FLAG_FAMILY:
            if fam in (UF2_FAMILY_ABSOLUTE, UF2_FAMILY_DATA):
                # picotool's --abs-block marker, block 0 of an RP2350 image.
                continue
            chip = UF2_FAMILY_CHIP.get(fam)
            if chip is None:
                error_str = f"block {blkno} has unknown chip family 0x{fam:08X}"
                raise ValueError(error_str)
            if (chips
                and chip not in chips):
                error_str = f"image mixes chips: {sorted(chips)[0]} and {chip}"
                raise ValueError(error_str)
            chips.add(chip)
        if size > UF2_BLOCK - 36:
            error_str = f"block {blkno} claims {size} payload bytes, more than a block holds"
            raise ValueError(error_str)
        if want is None:
            if addr != RP2040_FLASH_BASE:
                # A no_flash image targets SRAM, and writing it to flash offset 0 would brick the
                # board.
                where = ("SRAM" if addr >= SRAM_BASE else
                         f"0x{addr:08X}")
                extra = ("" if addr < SRAM_BASE else
                         " -- this is a RAM-only (no_flash) image and cannot "
                         "be flashed over the link")
                extra = extra or " -- this is not a whole firmware image"
                error_str = (f"starts at {where}, not the start of flash "
                             f"(0x{RP2040_FLASH_BASE:08X}){extra}")
                raise ValueError(error_str)
            want = addr
        if addr < want:
            # Going backwards is corruption.
            error_str = (f"block {blkno} targets 0x{addr:08X}, behind "
                         f"0x{want:08X} which comes next; blocks overlap")
            raise ValueError(error_str)
        if addr > want:
            # A forward gap is normal (picotool skips regions that stay erased).
            hole = addr - want
            if hole > FW_MAX_GAP:
                error_str = (f"block {blkno} jumps 0x{hole:X} bytes to "
                             f"0x{addr:08X}; that is not a hole in one image, it is two "
                             "images in one file")
                raise ValueError(error_str)
            out += b"\xFF" * hole
        out += b[32:32 + size]
        want = addr + size
    if not out:
        error_str = "no flashable blocks in the file"
        raise ValueError(error_str)
    # The chip is returned rather than judged here.
    return bytes(out), (sorted(chips)[0] if chips else None)


try: from afc_lib.utils import ERROR_STR
except:
    trace = traceback.format_exc()
    err_str = f"Error when trying to import from afc_lib.utils\n{trace}"
    raise error(err_str)

try: from afc_lib.bambu.protocol import (
    BambuBridge,
    FaultGuard,
    TRAY_NONE,
    TcpPort,
    routine_info,
    split_tcp_key,
    )
except:
    err_str = ERROR_STR.format(import_lib="afc_lib.bambu.protocol", trace=traceback.format_exc())
    raise error(err_str)

import afc_lib.bambu.protocol as _bridge_mod  # noqa: E402
from afc_lib.bambu.firmware import (  # noqa: E402
    crc8,
    crc16,
    is_bmcu,
    is_bmcu_uid,
    LaneStatus,
    lane_status_answer,
    lane_status_frame,
    manager as firmware_manager,
    model_name,
    pull_back_answer,
    pull_back_frame,
    PULL_BACK_MM,
    PULL_HOME,
    PULL_LENGTH,
    PULL_OUT,
    pulls_home,
    stage_answer,
    stage_frame,
    STAGE_MM,
    takes_pull_back,
    version_answer,
    version_query,
    )

try: from afc_lib.unit import afcUnit
except:
    err_str = ERROR_STR.format(import_lib="afc_lib.unit", trace=traceback.format_exc())
    raise error(err_str)

try: from extras.AFC_lane import AFCLaneState
except:
    err_str = ERROR_STR.format(import_lib="AFC_lane", trace=traceback.format_exc())
    raise error(err_str)

try: from afc_lib.rfid.core import (
    apply_filament_defaults,
    bambu_multi_color,
    bed_temp_for_material,
    build_filament_name,
    default_bed_temp_for_material,
    )
except:
    err_str = ERROR_STR.format(import_lib="AFC_RFID", trace=traceback.format_exc())
    raise error(err_str)


#: Bambu's own filament brand.
BAMBU_BRAND = "Bambu"


def _split_bambu_material(text: str) -> Tuple[str, str]:
    """
    Split a Bambu tag's filament name into its material and variant.

    :param text: the name, such as "PLA Matte" or "PETG HF"
    :return Tuple[str, str]: the material and the variant, "" for one the name does not have
    """
    parts = (text or "").split()
    if not parts:
        return "", ""
    return parts[0], " ".join(parts[1:])


def tag_nozzle_temp(info: dict) -> Optional[int]:
    """
    The nozzle temperature to use for a Bambu tag, which holds only a range: the middle of it.

    :param info: normalized bridge slot info
    :return Optional[int]: the middle of the range, its one end when the other is missing, or None
    """
    low, high = info.get("temp_min"), info.get("temp_max")
    if (low
        and high):
        return (int(low) + int(high)) // 2
    return high or low or None


def _materials_differ(lane_material: Any, tag_material: Any) -> bool:
    """
    Whether a lane's material and a tag's base material are plainly two different materials.

    :param lane_material: the lane's material text
    :param tag_material: the tag's base material, such as "PLA"
    :return bool: True only when no word of the lane's text matches
    """
    tag = [t for t in re.findall(r"[a-z0-9]+", str(tag_material or "").lower())
           if len(t) > 1]
    lane = [t for t in re.findall(r"[a-z0-9]+",
                                  str(lane_material or "").lower())
            if len(t) > 1]
    if (not tag
        or not lane):
        return False
    return not any(t.startswith(tag[0]) or tag[0].startswith(t) for t in lane)


SLOTS_PER_UNIT = 4

# Bambu's bus limit: up to 4 four-slot AMS + up to 8 single-slot AMS HT = 12 units.
MAX_AMS = 12
MAX_AMS_4SLOT = 4          # never more than 4 four-slot AMS (AMS1/AMS2)
MAX_AMS_HT = 8

# Only guards a fat-fingered config.
DRY_TEMP_HARD_MAX = 85
#: The longest cycle a printer offers, in minutes.
DRY_TIME_MAX = 1440


# The id byte is the bus address the firmware derives from the chain index.
def mc_id_for_index(idx: int) -> int:
    """
    The bus address the firmware enrolled chain index ``idx`` at.

    :param idx: The unit's chain index
    :return int: Its id byte: 0x00-0x03 for the boxed slots, 0x80 + (idx - 4) above them
    """
    i = int(idx)
    if i < 0:
        return 0
    return i if i < 4 else (0x80 + (i - 4)) & 0xFF


#: ``ams_model`` -> (has a heater, its dry_dev_addr, dry_max_temp).
_AMS_MODELS = {
    # heater dev_addr max_temp
    "ams1":    (False,  0x0700,   65),   # AMS (no heater)
    "ams2":    (True,   0x0700,   65),   # AMS 2 Pro
    "ht":      (True,   0x1800,   85),   # AMS HT
    # AFC_BridgeBox's own tags, which it writes into the sections it builds.
    "boxed":   (False,  0x0700,   65),   # 0x0700, generation unconfirmed
    "lite":    (False,  0x1200,   65),   # AMS Lite (no heater)
}

_HT_MODELS = ("ht",)
#: The AMS Lite: an A1's four-tray unit.
_LITE_MODELS = ("lite",)
#: Models whose insert measurement gets one automatic retry when it one-edges.
_RETRY_MEASURE_MODELS = _HT_MODELS + ("ams2",)

#: Why a bay is scanned: a spool was just put in, a new spool's scan had to be put off with its lane
#: on defaults, a command asked for the tag or for a measurement, or the unit read a new spool
#: without measuring it.
SCAN_INSERT = "insert"
SCAN_LATE = "late"
SCAN_ASKED = "asked"
SCAN_MEASURE = "measure"
SCAN_AGAIN = "again"


def check_ams_limits(models: List[str]) -> Optional[str]:
    """
    Validate configured AMS types against Bambu's bus limits: at most MAX_AMS_4SLOT four-slot AMS
    (ams1/ams2), MAX_AMS_HT AMS HT, MAX_AMS total.

    :param models: the ams_model of every [AFC_BambuAMS] unit on the bus
    :return Optional[str]: a description of any breach, or None if within limits
    """
    ht = sum(1 for m in models if m in _HT_MODELS)
    four = len(models) - ht
    problems = []
    if four > MAX_AMS_4SLOT:
        problems.append(f"{four} four-slot AMS (ams1/ams2) exceeds max {MAX_AMS_4SLOT}")
    if ht > MAX_AMS_HT:
        problems.append(f"{ht} AMS HT exceeds max {MAX_AMS_HT}")
    if len(models) > MAX_AMS:
        problems.append(f"{len(models)} total AMS exceeds max {MAX_AMS}")
    return "; ".join(problems) if problems else None


# Prep logo

def _ams_box_logo(title: str, n_slots: int, name: str) -> str:
    """
    AMS-style unit logo: a titled box with one spool bay per slot, fronted by the R/E/A/D/Y banner.

    :param title: text centered in the box header
    :param n_slots: number of spool bays to draw
    :param name: unit name appended below the box
    :return str: success-styled logo markup
    """
    n = max(1, int(n_slots) if n_slots else 1)
    bay_w = 3
    while n * bay_w + (n - 1) < len(title):
        bay_w += 1
    inner = n * bay_w + (n - 1)
    bar = "-" * bay_w
    spool = "O".center(bay_w)
    rows = [
        "+" + "-" * inner + "+",
        "|" + title.center(inner) + "|",
        "+" + "+".join([bar] * n) + "+",
        "|" + "|".join([spool] * n) + "|",
        "+" + "+".join([bar] * n) + "+",
    ]
    body = "\n".join(f"{banner}  {row}" for banner, row in zip("READY", rows))
    return f"<span class=success--text>{body}</span>\n   {name}\n"


def _ams_box_logo_error(title: str, n_slots: int, name: str) -> str:
    """
    Error variant of the AMS-style logo (red box, ERROR banner).

    :param title: text centered in the box header
    :param n_slots: number of spool bays to size the box for
    :param name: unit name appended below the box
    :return str: error-styled logo markup
    """
    n = max(1, int(n_slots) if n_slots else 1)
    bay_w = 3
    while n * bay_w + (n - 1) < len(title):
        bay_w += 1
    inner = max(n * bay_w + (n - 1), len("X ERROR"))
    rows = [
        "+" + "-" * inner + "+",
        "|" + title.center(inner) + "|",
        "+" + "-" * inner + "+",
        "|" + "X ERROR".center(inner) + "|",
        "+" + "-" * inner + "+",
    ]
    body = "\n".join(f"{banner}  {row}" for banner, row in zip("ERROR", rows))
    return f"<span class=error--text>{body}</span>\n   {name}\n"


def bridge_color_to_rgb(color: str) -> Optional[str]:
    """
    The RRGGBB part of the bridge's RRGGBBAA color.

    :param color: the bridge's 'color' field, "" without one
    :return Optional[str]: uppercase RRGGBB, or None for black, which no color reads as too
    """
    rgb = color[:6].upper()
    return rgb if rgb.strip("0") else None


def _color_key(color: Any) -> str:
    """
    A color as RRGGBB for comparison, whichever way it is written.

    :param color: a record's or a lane's color, or None
    :return str: uppercase RRGGBB, or "" when there is none
    """
    c = str(color or "").strip().lstrip("#").upper()
    return c[:6]


def _lane_color_is_records(lane: Any, info: dict) -> bool:
    """
    Whether an unbound lane's color says the bay's record is its spool's.

    :param lane: the lane mapped to the bay
    :param info: the bay's normalized record
    :return bool: True when the colors agree
    """
    lc = _color_key(lane.color)
    rc = info.get("color")
    if (lc
        and lc == rc):
        return True
    if (rc
        or not info.get("color_black")
        or lc not in ("", "000000")
        or not info.get("material")):
        return False
    if lc == "000000":
        return True
    _base, sub = _split_bambu_material(info.get("material"))
    return (bool(sub)
            and (lane.sub_type or "").strip().lower() == sub.lower())


def bridge_slot_to_info(slot: dict) -> dict:
    """
    Map a bridge slot dict to a normalized AFC slot_info dict.

    :param slot: One entry from a bridge status frame's 'slots' list
    :return dict: normalized info (present, state, material, sku, color, temps)
    """
    def known(key: str, least: int) -> Optional[int]:
        """
        A number of the slot, which the bridge sends as 0 or -1 while it has none.

        :param key: the bridge's name for it
        :param least: the lowest number that means something
        :return Optional[int]: the number, or None
        """
        value = slot.get(key, -1)
        return value if value >= least else None

    material = slot.get("material") or None
    color = slot.get("color") or ""
    # The tag's bed temperature first, the material table only when the tag is silent, which most
    # are.
    bed_temp = known("bedt", 1)
    bed_temp_source: Optional[str] = "tag"
    if bed_temp is None:
        bed_temp = bed_temp_for_material(material or "")
        bed_temp_source = "material" if bed_temp is not None else None
    return {
        "index": slot.get("i"),
        "present": bool(slot.get("present")),
        "state": slot.get("state") or "empty",
        "material": material,
        "sku": slot.get("sku") or None,     # Bambu profile code, such as GFA00
        # The tag's material variant id ("A00-M7"), which names its color.
        "variant_id": slot.get("vid") or None,
        "color": bridge_color_to_rgb(color),
        # A black tag, which "color" cannot say (it maps 000000 to None).
        "color_black": color.upper() == "000000FF",
        "temp_min": known("tmin", 1),
        "temp_max": known("tmax", 1),
        "weight": slot.get("weight") or None,
        # None when neither the tag nor the material gives one.
        "bed_temp": bed_temp,
        "bed_temp_source": bed_temp_source,
        # From the tag's persisted remain fraction.
        "remain_pct": known("remain", 0),
        # The tag UID.
        "rfid_uid": slot.get("uid") or None,
        "tray_uid": slot.get("tray_uid") or None,
        # The firmware's scan verdict.
        "scan_seq": slot.get("sseq"),
        "scan_res": slot.get("sres"),
        # The measured percent, attributed by the firmware to the bay that produced it, which the
        # host cannot tell.
        "meas_pct": known("mpct", 0),
        "meas_seq": slot.get("mseq"),
        # The radius (mm) that percent came from.
        "meas_radius_mm": known("mrad", 1),
        # The firmware still owes this bay a re-read.
        "reread_pending": bool(slot.get("rrq")),
        # The bay's outlet (hub) sensor, raw (see HUB_EMPTY_MAX).
        "hub_raw": known("hubv", 1),
    }


def build_slot_map(lanes: Dict[str, Any], slots_per_unit: int) -> Dict[str, int]:
    """
    Map each lane name to its 0-based slot from its 1-based config index.

    :param lanes: The unit's lane objects keyed by name (each has .index)
    :param slots_per_unit: Number of slots this unit exposes
    :return Dict[str, int]: lane name -> 0-based slot index
    :raises ValueError: on an out-of-range or duplicate lane index
    """
    slot_map: Dict[str, int] = {}
    owner: Dict[int, str] = {}
    for name, lane in lanes.items():
        idx = lane.index
        if not 1 <= idx <= slots_per_unit:
            error_str = (f"lane '{name}' has index {idx}, outside this unit's slots "
                         f"1..{slots_per_unit}")
            raise ValueError(error_str)
        slot = idx - 1
        if slot in owner:
            error_str = (f"lanes '{owner[slot]}' and '{name}' both map to slot {slot} "
                         f"(index {idx}); each lane needs a unique index")
            raise ValueError(error_str)
        owner[slot] = name
        slot_map[name] = slot
    return slot_map


def prep_lane_state(info: dict, tool_loaded: bool, online: bool,
                    fallback_material: Optional[str] = None) -> tuple:
    """
    Compute a lane's PREP-time state from cached bridge slot info.

    :param info: The cached slot info dict (from bridge_slot_to_info)
    :param tool_loaded: Whether this lane's filament is threaded to the toolhead
    :param online: Whether the AMS is answering the bridge's master poll
    :param fallback_material: Material to show when the slot's tag hasn't been read yet (the AMS
    HT's read lands ~20s after boot, after PREP prints; AFC's saved lane material fills the gap)
    :return tuple: (prep_state, loaded_to_hub, load_state, message)
    """
    present = bool(info.get('present'))
    if present:
        msg = "<span class=success--text>LOCKED AND LOADED</span>"
        mat = info.get('material') or fallback_material
        if mat:
            msg += f" ({mat})"
    else:
        msg = 'EMPTY READY FOR SPOOL'
    if not online:
        msg += " <span class=warning--text>(AMS offline)</span>"
    return present, present, bool(tool_loaded), msg


def unit_env(latest: Optional[dict], ams_index: int) -> tuple:
    """
    Extract (humidity_pct, temperature_c) for a unit from a bridge status frame.

    :param latest: A bridge status dict (or None)
    :param ams_index: This unit's AMS number
    :return tuple: (humidity or None, temperature_c or None)
    """
    if not latest:
        return None, None
    for u in latest.get("units") or []:
        if u.get("n") == ams_index:
            h, t = u.get("humidity"), u.get("temp")
            hum = h if (isinstance(h, int)
                        and h >= 0) else None
            tmp = round(t / 10.0, 1) if (isinstance(t, int)
                                         and t >= 0) else None
            return hum, tmp
    return None, None


# How long after a STOP live chamber telemetry is ignored.
DRY_STOP_GRACE = 25.0

#: A narration line from before clear_dry_error() can arrive after a start.
DRY_REFUSE_GRACE = 20.0

#: How long an HT dry may stay silent before it counts as never started, in seconds.
DRY_SILENT_GRACE = 45.0

#: How long past its commanded length, or past the end of its own countdown, a dry cycle may run
#: before the host calls it finished, in seconds.
DRY_FINISH_GRACE = 120.0

#: Volts above which an AMS 2 Pro runs on its own 24 V adapter rather than the bus wire.
EXT_SUPPLY_MIN_V = 18.0

#: How stale a drying unit's supply reading may be before it stops counting, in seconds (four missed
#: ~10 s lines).
EXT_SUPPLY_MAX_AGE = 45.0


def _unit_tool_loaded(unit: Any) -> bool:
    """
    Is any lane on this unit threaded to the toolhead?

    :param unit: the AMS unit
    :return bool: True if a slot-mapped lane on this unit is tool_loaded
    """
    return any((lane.tool_loaded
                and unit._slot_of(lane) is not None)
               for lane in unit.lanes.values())


def _lane_in_toolhead(unit: Any) -> Any:
    """
    A lane of this unit that is in a toolhead: loaded, loading or unloading.

    :param unit: the AMS unit
    :return: the first such lane, or None
    """
    for lane in unit.lanes.values():
        if (lane.tool_loaded
            or lane.status in (AFCLaneState.TOOL_LOADED,
                               AFCLaneState.TOOL_LOADING,
                               AFCLaneState.TOOL_UNLOADING)):
            return lane
    return None


def _refuse_while_printing(printer: Any, reactor: Any, gcmd: Any, cmd: str) -> None:
    """
    Raise a gcode error if a print is running or paused.

    :param printer: Klipper printer object
    :param reactor: reactor supplying monotonic time
    :param gcmd: the command being refused, for its error type
    :param cmd: command name for the message
    """
    ps = printer.lookup_object("print_stats", None)
    state = ps.get_status(reactor.monotonic()).get("state") if ps is not None else None
    if state in ("printing", "paused"):
        error_str = f"{cmd}: not while a print is active (print_stats state={state})"
        raise gcmd.error(error_str)


BUFFER_COMPRESSED_AT = 66
BUFFER_EXPANDED_AT = 33


def _buffer_state(buff: Optional[int]) -> Optional[str]:
    """
    Map the AMS FPS fullness (0..100) to an FPS-style state string.

    :param buff: fullness 0..100 (100=compressed/fed, 0=expanded/demand), or None
    :return Optional[str]: "compressed" | "neutral" | "expanded", or None if unknown
    """
    if buff is None:
        return None
    if buff >= BUFFER_COMPRESSED_AT:
        return "compressed"
    if buff <= BUFFER_EXPANDED_AT:
        return "expanded"
    return "neutral"


# Virtual FPS-buffer ADC pin.
_BUFFER_CHIP_NAME = "bambu_buffer"


class _BambuBufferADC:
    """
    MCU_adc-compatible virtual pin.
    """

    def __init__(self, chip: "_BambuBufferChip") -> None:
        """
        Bind this virtual pin to its owning chip.

        :param chip: the _BambuBufferChip that streams samples into it
        """
        self._chip = chip
        self._callback: Optional[Callable] = None

    def setup_adc_sample(self, *args: Any, **kwargs: Any) -> None:
        """
        Accept and ignore hardware sample timing: samples are pushed.

        :param args: whatever the caller's Klipper/Kalico signature passes
        :param kwargs: likewise
        """
        return None

    def setup_minmax(self, *args: Any, **kwargs: Any) -> None:
        """
        Accept and ignore ADC range checking: there is no real ADC.

        :param args: whatever the caller's Klipper/Kalico signature passes
        :param kwargs: likewise
        """
        return None

    def setup_adc_callback(self, report_time: Any, callback: Any = None) -> None:
        """
        Register the consumer's sample callback.

        :param report_time: Klipper passes (report_time, cb); Kalico passes only (cb), in which case
        this IS the callback
        :param callback: the callback, in the two-argument signature
        """
        # Klipper: (report_time, cb).
        self._callback = report_time if callback is None else callback

    def get_mcu(self) -> Any:
        """
        Name the MCU this pin claims to live on.

        :return Any: the primary MCU object
        """
        return self._chip.printer.lookup_object("mcu")

    def push(self, value: float) -> None:
        """
        Deliver one buffer sample to the registered consumer.

        :param value: the buffer reading, 0..1
        """
        cb = self._callback
        if cb is not None:
            # Single-arg form: AFCFPSBuffer._adc_callback timestamps it itself.
            cb(value)


class _BambuBufferChip:
    """
    Host pin chip exposing one bus master's buffer as a virtual ADC.
    """

    def __init__(self, unit: Any, name: str = _BUFFER_CHIP_NAME,
                 report_time: float = 0.100) -> None:
        """
        Register the chip with Klipper's pin registry and arm its timer.

        :param unit: the AFC_BambuAMS unit whose master's buffer this reads
        :param name: chip name an [AFC_buffer] adc_pin references
        :param report_time: seconds between pushed samples
        """
        self.printer = unit.printer
        self._unit = unit
        # The units behind this buffer, which a scout stub is not.
        self._units: List[Any] = []
        self.add_unit(unit)
        self._name = name
        self._report_time = report_time
        self._pins: List[_BambuBufferADC] = []
        self._timer = None
        self.printer.lookup_object("pins").register_chip(name, self)
        self.printer.register_event_handler("klippy:ready", self._start)

    def setup_pin(self, pin_type: str, pin_params: dict) -> _BambuBufferADC:
        """
        Hand out a virtual ADC pin for this chip.

        :param pin_type: Klipper pin type; only "adc" exists here
        :param pin_params: parsed pin parameters (unused)
        :return _BambuBufferADC: the new pin
        """
        if pin_type != "adc":
            error_str = f"{self._name} only provides 'adc' pins (use adc_pin: {self._name}:fps)"
            raise self.printer.config_error(error_str)
        adc = _BambuBufferADC(self)
        self._pins.append(adc)
        return adc

    def _start(self, *args: Any) -> None:
        """
        klippy:ready callback: start the sample timer once.

        :param args: event arguments (unused)
        """
        if self._timer is None:
            reactor = self.printer.get_reactor()
            self._timer = reactor.register_timer(self._update, reactor.NOW)

    def add_unit(self, unit: Any) -> None:
        """
        Add a unit behind this chip's buffer. The first real unit takes a scout stub's place.

        :param unit: the AFC_BambuAMS unit, or a scout stub
        """
        if getattr(unit, "scout_stub", False):
            return
        if getattr(self._unit, "scout_stub", False):
            self._unit = unit
        if unit not in self._units:
            self._units.append(unit)

    def drop_unit(self, unit: Any) -> None:
        """
        Take a unit out from behind this chip's buffer, so its reading no longer feeds it.

        :param unit: the AFC_BambuAMS unit
        """
        if unit in self._units:
            self._units.remove(unit)

    def _reading(self) -> Optional[float]:
        """
        The buffer value to publish. Every unit behind the buffer reports it, and the one a motion
        report names has the newest reading. A unit that is only assumed to be behind this buffer
        may report another one, so it is read when no other unit has a reading.

        :return Optional[float]: 0.0..1.0, or None while no unit on this chip has a reading
        """
        units = sorted(self._units,
                       key=lambda u: (u.buffer_assumed, not u.buffer_reading_live()))
        for unit in units:
            v = unit.fps_buffer_value()
            if v is not None:
                return v
        return None

    def _update(self, eventtime: float) -> float:
        """
        Timer callback: push the buffer's live value to every pin.

        :param eventtime: reactor time of this firing
        :return float: the next firing time
        """
        v = self._reading()
        if v is not None:
            for adc in self._pins:
                adc.push(v)
        return eventtime + self._report_time


def _register_bambu_buffer_chip(unit: Any) -> None:
    """
    Register a buffer ADC chip for this unit's bus master, once per master.

    :param unit: the AFC_BambuAMS unit registering
    """
    printer = unit.printer
    chips = getattr(printer, "_bambu_buffer_chips", None)
    if chips is None:
        chips = {}
        printer._bambu_buffer_chips = chips
    name = getattr(unit, "buffer_chip_name", _BUFFER_CHIP_NAME)
    chip = chips.get(name)
    if chip is not None:
        chip.add_unit(unit)
        return
    chips[name] = _BambuBufferChip(unit, name)


# The AMS meters its own moves.
NOMINAL_MMPS = 20.0
MAX_MMPS = 30.0

# Not configurable: the hub is virtual, and this only sizes a deadline.
DIST_HUB_MM = 250.0
#: The printer-style arrival.
ARRIVAL_DRIVE_MM = 50.0
ARRIVAL_MIN_S = 1.5
#: How close to its measured path the odometer must be before a full buffer counts as the arrival.
ARRIVAL_PATH_MARGIN_MM = 100.0

# Until the unit reports its own.
DEFAULT_BOWDEN_MM = 3000.0
# A printed tail ends this many mm early: a runout is seen a little after the spool's end passed,
# and past the end the print would run dry.
TAIL_SHORT_MM = 50.0
# The most filament there is between a bay's inlet switch, which reports the runout first, and its
# outlet switch, where the path length begins.
TAIL_INLET_MM = 250.0

# A toolhead sensor that still reads empty after this many mm more ends a tail that its own runout
# event did not.
TAIL_EMPTY_MM = 30.0

# The unit's own figure moves a few mm between calibrations.
PATH_ADOPT_TOLERANCE_MM = 25.0


#: Cadence (ms) sent as `armms` for the idle 11/04 keep-alive sweep, 10 min so effectively off.
FOLLOW_ARM_MS = 600000.0

#: Settle time before announcing to a freshly connected Pico.
ANNOUNCE_SETTLE_S = 1.0
#: Settle time after a chain relink before the units re-announce, so config is not written to units
#: that are about to be renumbered.
RELINK_SETTLE_S = 3.0

#: The ``fstate`` of a status frame while the unit neither moves nor assists.
AMS_MODE_IDLE = 0

#: Hard ceiling on any single move's watchdog, in seconds.
MOVE_DEADLINE_MAX_S = 35.0

#: The bridge ends a pull back after this long, in seconds.
RETRACT_MAX_S = 60.0

#: After a feed is stopped: the longest its reports are waited for, and how long they have to
#: stay quiet before the next move is sent, in seconds.
FEED_STOP_MAX_S = 6.0
FEED_STOP_QUIET_S = 1.0

#: How far before a retract wait its ran-out report reaches back for the unit's narration, in
#: seconds.
DEADLINE_REPORT_BACK_S = 15.0

#: How many narration lines that report quotes, and how much of each.
DEADLINE_REPORT_LINES = 6
DEADLINE_REPORT_CHARS = 70

#: Ceiling on the load-to-sensor window.
LOAD_SENSOR_MAX_S = 180.0

#: How long a buffer that stands in for a toolhead sensor gets to read empty once it was reset,
#: before a feed that ends on it, in seconds.
GATE_CLEAR_MAX_S = 3.0

#: How far the end that a dry countdown announces may move within one run, in seconds. The unit's
#: own moves by one in ten minutes; the rest is for a status frame that comes late.
DRYREM_END_SLACK_S = 5.0

#: How far a countdown must run down with the clock before it is taken for a dry, in seconds. A
#: damaged reply leaves a stray number, and two of those can be a second apart by chance.
DRYREM_RUN_S = 10

#: mm/s used only to size a watchdog deadline.
DEADLINE_MMPS = 60.0

#: AMS Lite unload: the retract's runaway size, and how long the toolhead sensor gets to clear
#: before the unload is called failed.
LITE_UNLOAD_GUARD_MM = 300.0
LITE_UNLOAD_MAX_S = 20.0
#: The AMS Lite's drive speed on the bench (mm/s).
LITE_MMPS = 30.0
#: How far past its path an AMS Lite load may feed, by its odometer, before the filament is taken to
#: be going somewhere other than the toolhead.
LITE_OVERFEED_MM = 250.0
#: The same for a BMCU, as a share of its path: each lane has a wheel of its own, and one can count
#: a third less than the lane the path was measured on.
BMCU_OVERFEED_SHARE = 0.5
#: A BMCU lane's buffer pressed this far (percent, 50 at rest) during a feed is at the extruder
#: gears, where its firmware stops. A splitter's drag presses it up to 76 percent.
BMCU_FULL_PCT = 80
#: A BMCU's drive gear can slip before its buffer is that full, which grinds the filament at the
#: extruder gears. So from this many percent on, the feed is stopped for the extruder to try to take
#: the filament, and goes on when it does not.
BMCU_TRY_PCT = 75
#: The gear can slip even sooner, but drag on the way does not press the buffer this many percent
#: for BMCU_SLIP_MM, so that stops the feed as well. Once the extruder has missed the filament, the
#: percentage alone is enough.
BMCU_SLIP_PCT = 70
BMCU_SLIP_MM = 20.0
#: How often the extruder may miss it like that where its path ends, before the load gets no more
#: than the retry of any other load.
BMCU_END_TRIES = 3
#: Fed this many mm past its path, a load is stopped for that with its buffer pressed less.
BMCU_PAST_MM = 30.0
#: How many percent it has to be pressed all that way. Its firmware feeds slower from there on.
BMCU_PRESSED_PCT = 62
#: The same while the path is not known. Drag on the way seldom presses it this far for as long.
BMCU_HARD_PCT = 72
#: The first try after one that failed is BMCU_PAST_MM on, each later one this many times as far.
BMCU_PAST_TIMES = 3
#: After each pull of the extruder a BMCU feeds until its buffer is pressed again, this many percent
#: less than at the end of its feed, so that neither its gear slips nor a lane that only drag held
#: moves on.
BMCU_AGAIN_PCT = 5
#: What it feeds for that is what the extruder drew, give or take this share of the pull. A tip that
#: is stuck on the way moves on a little by itself, and one that comes free runs on.
BMCU_AGAIN_SHARE = 0.4
#: The slowest a BMCU feeds, in mm/s, with its buffer pressed.
BMCU_SLOW_MMPS = 10.0
#: How long an AMS Lite's odometer may stand still mid-feed before the feed counts as stopped, in
#: seconds.
LITE_STALL_S = 1.2
#: How long from the first reading a feed may show no movement at all before it counts as stopped
#: where it began.
LITE_START_S = 3.0
#: A feed from a fresh spool that stops short of this share of the learned path may be jammed, so it
#: waits for the unit's own stall report.
LITE_JAM_SHARE = 0.75
#: A fault the AMS Lite still shows this soon after the first kick may be the last one, which the
#: bridge is clearing (00 for 0.3s, then the select).
LITE_FAULT_GRACE_S = 3.0
#: The grip check after a load.
LITE_GRIP_MIN_STN_MM = 10.0
LITE_GRIP_SHARE = 0.25
LITE_GRIP_WAIT_S = 2.0
LITE_ODOM_STEP_MM = 1.5
#: How long an AMS Lite that flagged its own stall is cleared (00) before it is told to hold its
#: tray, as the A1 starts a retry.
LITE_CLEAR_S = 0.3
#: In a print: how far the extruder may push with no odometer step before the filament counts as
#: stopped.
LITE_CLOG_MM = 60.0
LITE_CLOG_GAP_S = 5.0
#: A boxed unit (AMS, AMS 2, AMS HT) ends a feed by itself at this length, in mm, and latches in its
#: error state.
BOXED_FEED_MAX_MM = 5000.0
#: A load it has fed this far, in mm, is stopped before that: its tube is not connected, or its
#: feeder turns on filament that is stuck.
BOXED_FED_OUT_MM = 4800.0
#: In a print, on a boxed unit (AMS, AMS 2, AMS HT).
FEED_STOP_MM = 100.0
FEED_STOP_SWING = 0.15
#: The grip check after a boxed unit's load.
GRIP_DROP = 0.15
GRIP_WAIT_S = 3.0
#: A lane the extruder did not take is backed off this far and fed again, this many times, before
#: the load fails.
GRIP_BACK_MM = 50.0
GRIP_RETRIES = 1
#: A BMCU that takes its pull back length from the host answers the length at once: how long to
#: wait for that answer, and how many unanswered unloads in a row before it is sent no more.
PULL_BACK_WAIT_S = 1.0
PULL_BACK_TRIES = 2
#: How often an unload that left filament at the toolhead is asked for again.
UNLOAD_KICKS = 2
#: How long a filament switch gets to read empty after a pull back, in seconds.
SWITCH_CLEAR_S = 2.0
#: How far past the splitter's switch a pull back ends when its hub sets no `hub_clear_move_dis`,
#: in mm, and how many short pulls a BMCU gets to be there.
HUB_CLEAR_MM = 65.0
HUB_CLEAR_TRIES = 4
#: Sends of the pull back length on one unload before it counts as unanswered.
PULL_BACK_SENDS = 5
#: The slowest a BMCU pulls back, in mm/s (its firmware runs at 60), and the time added on top, so
#: an unload waits out the whole pull back before it checks the toolhead or kicks the unit again.
PULL_BACK_MMPS = 50.0
PULL_BACK_MARGIN_S = 10.0
#: A BMCU pulls back this much less than the unload length (never more than half of it), so the tip
#: stays at its lane switch and the lane still reads loaded.
BMCU_PULL_SHORT_MM = 50.0
#: A BMCU neither measures a spool nor reads its tag, so these start off on one unless the config
#: sets them.
BMCU_OFF = ("measure_on_insert", "auto_scan")
#: The fields of a bridge status frame's slot that describe the spool in it.
SPOOL_FIELDS = frozenset(("material", "sku", "vid", "color", "tmin", "tmax", "bedt", "weight",
                          "remain", "uid", "tray_uid"))
#: A BMCU feeds on past the toolhead sensor until it stops on its own buffer, with the filament
#: pressed into the extruder gears as a printer's load leaves it: at most this far and this long,
#: and it counts as stopped once its odometer gains no more than BMCU_PRESS_STILL_MM in
#: BMCU_PRESS_STILL_S.
BMCU_PRESS_MAX_MM = 100.0
BMCU_PRESS_MAX_S = 5.0
BMCU_PRESS_STILL_MM = 3.0
BMCU_PRESS_STILL_S = 0.6
#: A BMCU that stopped short of the path has the extruder turned to find out if the tip is there.
#: Feeding this much more than the extruder drew means something else had stopped it: over a 36mm
#: draw one fed 40 to 61mm at the gears, and 78 to 84mm short of them.
BMCU_GRIP_OVER_MM = 34.0
#: How often a BMCU is asked for a lane's odometer before and after that draw, about 0.2s apart. An
#: answer can be lost on a busy bus, or held up for a second or two by a WiFi link.
BMCU_GRIP_ASKS = 10
#: Drag can stop a BMCU anywhere in a long tube. While each try gets GRIP_BACK_MM farther than the
#: one before, a load is fed again up to this often.
BMCU_REFEEDS_MAX = 20
#: A BMCU that did not take the unload length pulls back its own (200mm on most) and is asked again
#: until the whole length is back: at most BMCU_STEPS_MAX asks, each over once its odometer has held
#: still BMCU_STEP_STILL_S (or never started within BMCU_STEP_START_S, or ran BMCU_STEP_MAX_S). A
#: pull back that gains under BMCU_STEP_MIN_MM reached the unit's own lane sensor; one that ends
#: more than BMCU_STEP_FORWARD_MM ahead of its furthest point back was fed forward again.
BMCU_STEPS_MAX = 60
BMCU_STEP_STILL_S = 1.0
BMCU_STEP_START_S = 3.0
BMCU_STEP_MAX_S = 20.0
BMCU_STEP_MIN_MM = 20.0
BMCU_STEP_FORWARD_MM = 50.0
#: A BMCU that took the unload length says nothing when its pull back ends, so the unload waits for
#: its odometer to stop instead: started within this long, or not at all.
BMCU_PULL_START_S = 10.0
#: One that has not started after this many seconds is told again, and one that is this many mm
#: further back has.
BMCU_PULL_AGAIN_S = 1.0
BMCU_PULLED_MM = 5
#: A gear that slips on filament that stands still keeps the buffer pulled out at a level that
#: hardly changes. Filament that moves jerks at it, or on a smooth path keeps it nearer to 50. So
#: the gear slips when over BMCU_SPIN_MM of the odometer the buffer stays in this range of percent,
#: with no more than BMCU_SPIN_BAND_PCT between its lowest and its highest level. It can take hold
#: again by itself after some 350mm. At 0 the buffer is pulled out all the way, which tells nothing.
BMCU_SPIN_MM = 600
BMCU_SPIN_PCT = (1, 20)
BMCU_SPIN_BAND_PCT = 5
#: How often a BMCU that answers the lane status op is asked while it moves filament. Asked every
#: 0.1s it left the bridge no room to read the odometer, which then seemed to stand still.
BMCU_STATUS_S = 0.25
#: How long after a BMCU did not answer how far to stage a lane it is told again.
BMCU_TELL_AGAIN_S = 10.0
#: A BMCU's set pull back is taken as changed when one differs from it by more than this, in mm.
BMCU_SET_PULL_SAME_MM = 20.0
#: The least of the length it was asked that counts as unloaded, where no sensor can say so.
BMCU_PULL_SHARE = 0.75
#: The bridge keeps its last odometer reading once one reaches 10 km. A BMCU's odometer counts from
#: power on, so a reading this close to that may have stopped moving.
BMCU_ODOM_TRUST_MM = 9999000.0
#: The AMS Lite's own error bytes (reply [33:35]).
_LITE_ERRORS = {(2, 1): "its feed stalled", (2, 2): "its retract stalled"}
#: AMS Lite `mode`: combined runs its trays through one splitter into one toolhead. direct, one tray
#: per toolhead, is refused until it is built.
LITE_MODE_COMBINED = "combined"
LITE_MODE_DIRECT = "direct"


def _gcmd_int(gcmd: Any, name: str, default: int, minval: int, maxval: int) -> int:
    """
    Read an integer parameter that may be written in hex.

    :param gcmd: The Klipper GCodeCommand
    :param name: Parameter name
    :param default: Value when the parameter is absent
    :param minval: Lowest accepted value, inclusive
    :param maxval: Highest accepted value, inclusive
    :return int: the parsed value
    :raises gcmd.error: when the value is no number or out of range
    """
    raw = gcmd.get(name, "")
    if not raw.lower().startswith("0x"):
        return gcmd.get_int(name, default, minval=minval, maxval=maxval)
    try:
        val = int(raw, 16)
    except ValueError:
        error_str = f"Error on '{gcmd.get_commandline()}': unable to parse {raw}"
        raise gcmd.error(error_str)
    if not minval <= val <= maxval:
        error_str = (f"Error on '{gcmd.get_commandline()}': {name}={raw} is outside "
                     f"{minval}..{maxval}")
        raise gcmd.error(error_str)
    return val


def clamp_speed(mmps: float, ceiling: float) -> float:
    """
    Clamp a requested speed into (0, ceiling].

    :param mmps: Requested speed in mm/s
    :param ceiling: Maximum allowed speed in mm/s
    :return float: the clamped speed
    """
    if mmps <= 0:
        return ceiling
    return min(mmps, ceiling)


#: Narration fragments that are link/keep-alive chatter, not a reason.
_FAULT_NOISE = ("[AMS_COMMON]", "[AMS_LINK]", "[AMS_IDLE]", "[AMS_LED]TRAY")

# The AMS 1 states its give-up verdict on keep-alive tags the chatter filter would drop, so those
# fragments are kept for the message.
_FAULT_SIGNAL = re.compile(r"state:[67]|en:0,\s*mode:7|stall|finish -1|timeout error", re.I)


def _register_lane_command(unit: Any, cmd: str, handler: Callable, desc: str,
                           unit_alone: bool = False) -> None:
    """
    Register a command that acts on one lane: UNIT= as usual, and LANE= alone.

    :param unit: the unit (afcBambuAMS) registering; ``unit.gcode`` is used
    :param cmd: the command name
    :param handler: the unit's handler for it
    :param desc: the command's help text
    :param unit_alone: the command also runs with UNIT= and no LANE=, so the refusal of a bare
    command may offer UNIT=
    """
    unit.gcode.register_mux_command(cmd, "UNIT", unit.name, handler, desc=desc)
    unit._lane_handlers[cmd] = handler
    try:
        unit.gcode.register_mux_command(
            cmd, "UNIT", None,
            lambda gcmd: _run_by_lane(unit.printer, cmd, gcmd, unit_alone=unit_alone), desc=desc)
    except error:
        pass                    # another unit on this printer claimed it


def _run_by_lane(printer: Any, cmd: str, gcmd: Any, unit_alone: bool = False) -> None:
    """
    Run ``cmd`` on the Bambu unit holding the lane named by LANE=.

    :param printer: the Klipper printer
    :param cmd: the command name
    :param gcmd: the Klipper GCodeCommand
    :param unit_alone: the command also runs with UNIT= and no LANE=
    """
    lane_name = gcmd.get("LANE", None)
    units = [unit for _, unit in printer.lookup_objects("AFC_BambuAMS")]
    names = ", ".join(sorted(unit.name for unit in units))
    # No angle brackets in these.
    if not lane_name:
        if unit_alone:
            error_str = (f"{cmd}: needs LANE= (one lane) or UNIT= (every slot on that "
                         f"unit). Bambu units: {names}")
            raise gcmd.error(error_str)
        error_str = f"{cmd}: needs LANE= naming the lane"
        raise gcmd.error(error_str)
    for unit in units:
        if lane_name in unit.lanes:
            unit._lane_handlers[cmd](gcmd)
            return
    error_str = f"{cmd}: no Bambu unit holds a lane named '{lane_name}' (Bambu units: {names})"
    raise gcmd.error(error_str)


def _fault_reason(text: str) -> str:
    """
    The part of the AMS's narration that says why, without the chatter.

    :param text: the raw narration buffer at the moment of the fault
    :return str: the meaningful fragments, or the original if none stand out
    """
    if not text:
        return text
    parts = [p.strip() for p in re.split(r"(?=\[AMS_)", text) if p.strip()]
    keep = [p for p in parts
            if (not p.startswith(_FAULT_NOISE)
                or _FAULT_SIGNAL.search(p))]
    return "  ".join(keep) if keep else text.strip()


# "assist finish stall! pos:-0.27->0.64".
_ASSIST_STALL_RE = re.compile(r"assist finish stall!\s*pos:(-?\d+(?:\.\d+)?)->(-?\d+(?:\.\d+)?)")

#: Narration that states a stall, as opposed to a unit still parked from one.
_STALL_WORDS_RE = re.compile(r"stall|finish -1|timeout error")

#: Buffer position at or above which an assist stall means the AMS overfed.
OVERFEED_BUFFER_POS = 0.5


def _overfeed_stall(text: str) -> Optional[Tuple[float, float]]:
    """
    The buffer positions of an assist stall that ended with the buffer squeezed.

    :param text: the raw narration buffer at the moment of the fault
    :return tuple: (start, end) positions, or None if not an overfeed
    """
    if not text:
        return None
    m = _ASSIST_STALL_RE.search(text)
    if m is None:
        return None
    start = float(m.group(1))
    end = float(m.group(2))
    if end < OVERFEED_BUFFER_POS:
        return None
    if end <= start:
        return None
    return (start, end)


#: How long the bridge link may be down during a load before feeding stops.
LINK_DOWN_GRACE_S = 12.0

#: What an operator does after clearing a failed load.
_RETRY_HINT = "Once the path is clear, run AFC_BAMBU_FAULT_RELOAD to retry the load"


def _bridge_log_tag(serial_port: str) -> str:
    """
    Short, stable tag naming a bus master for its narration log.

    :param serial_port: the port this master is reached on
    :return str: a filename-safe tag, or "" for the first master
    """
    if not _bridge_mod._BRIDGES:
        return ""
    base = str(serial_port).rsplit("/", 1)[-1]
    safe = "".join(c if (c.isalnum()
                         or c in "-_") else "_" for c in base)
    return safe[-24:].strip("_") or "alt"


# AFC unit

class _ScanCycle:
    """
    A tag scan the unit was sent, kept until the bridge takes the next one.
    """

    def __init__(self, slot: int, sent: float, kind: str, percent: bool) -> None:
        """
        Note a scan that goes out.

        :param slot: 0-based AMS slot index of the bay
        :param sent: when it goes out, on the reactor's clock
        :param kind: why the bay is scanned, one of the SCAN_ kinds
        :param percent: whether the unit measures the spool too
        """
        #: The bay, None once its spool came out.
        self.slot: Optional[int] = slot
        self.sent = sent
        self.kind = kind
        #: Whether the measured percent is still to come.
        self.percent = percent
        #: Whether measuring was switched on for this scan alone.
        self.switched_on = False


class afcBambuAMS(FaultGuard, afcUnit):
    """
    AFC unit for a stock Bambu AMS behind the Pico Bambu-Bus bridge.
    """

    SLOTS_PER_UNIT = SLOTS_PER_UNIT

    #: The bridge ignores a bay's next scan when the last one was sent a shorter time ago.
    SCAN_AGAIN_S = 60.0

    # Backstop for the firmware-verdict path (scan_seq/scan_res).
    SCAN_VERDICT_CAP = 90.0

    # Retry interval for an unbound lane whose Spoolman lookup got no answer.
    LOOKUP_RETRY_S = 30.0

    # How long a bay must stay occupied after an insert during a print before its lane goes on
    # defaults.
    DEFAULTS_SETTLE_S = 2.0

    DRY_STOP_GRACE = DRY_STOP_GRACE

    def __init__(self, config: Any) -> None:
        """
        Set up one Bambu AMS unit from its config section.

        :param config: Klipper ConfigWrapper for this [AFC_BambuAMS] section
        """
        super().__init__(config)
        self.type = config.get("type", "BambuAMS")
        # Left at 0, the tail length is this unit's own path, looked up when a spool runs out.
        self._tail_from_path = self.tail_size <= 0
        # Optional: a renamed or removed unit can leave a section behind in AFC_auto_vars.cfg, and
        # that must not stop the printer booting.
        self.serial_port = config.get("serial_port", None)
        # Only when set by hand.
        self.tcp_key, self._tcp_key_store = split_tcp_key(config.get("tcp_key", None))
        self.baud = config.getint("baud", 115200)
        # The AMS motors do the feeding, so AFC_lane.move_to routes moves to lane_move().
        self.stepperless_drive = True
        # Long on purpose: a short one kills good loads, and the unit writes its measured path back
        # after the first load.
        self.afc_bowden_length = config.getfloat("afc_bowden_length", DEFAULT_BOWDEN_MM, above=0.0)
        self.afc_unload_bowden_length = config.getfloat("afc_unload_bowden_length",
                                                        self.afc_bowden_length, above=0.0)
        # Pulse this many mm at a time, up to this many seconds, when the main feed under-shot the
        # toolhead sensor (as AFC_ACE does).
        self.load_retry_pulse = config.getfloat("load_retry_pulse", 100.0, minval=1.0)
        self.load_retry_timeout = config.getfloat("load_retry_timeout", 40.0, minval=1.0)
        # Spaced to let one AMS stall-retry cycle finish.
        self.load_retry_interval = config.getfloat("load_retry_interval", 4.0, minval=0.5)
        # Off by default: reeling back fights the AMS's own retries.
        self.reel_back_on_load_fail = config.getboolean("reel_back_on_load_fail", False)
        # A stall the AMS did not declare gets the printer's "Retry" (re-home, then re-feed) this
        # many times.
        self.load_recover_attempts = config.getint("load_recover_attempts", 2, minval=0)
        # So the gears grip without being mid-advance when the AMS pulls back.
        self.tool_bite_mm = config.getfloat("tool_bite_mm", 0.0, minval=0.0)
        # Cap (s) on waiting for the unit to stop after the toolhead sensor trips.
        self.arrival_assist_delay_s = config.getfloat("arrival_assist_delay_s", 4.0, minval=0.0)
        # printer: a load the buffer finds at the toolhead is handed over as Bambu's printers do.
        # stop: its feed just ends.
        self.arrival_handoff = config.getchoice("arrival_handoff",
                                                {"stop": "stop", "printer": "printer"}, "printer")
        self.arrival_buffer = config.getfloat("arrival_buffer", 0.8, minval=0.3, maxval=1.0)
        self._arrival_driving = False
        self.eject_buffer = config.getfloat("eject_buffer", 200.0, minval=0.0)
        self.variant = config.getchoice("variant",
                                        {"auto": "auto", "ams": "ams", "lite": "lite"}, "auto")
        self.ams_index = config.getint("ams_index", 0, minval=0, maxval=MAX_AMS - 1)
        # Frozen before UID resolution.
        self._bind_rank = self.ams_index
        # Chain indices reshuffle across power cycles, so the index carrying this UID becomes
        # ams_index on connect.
        self.unit_uid = (config.get("unit_uid", "") or "").strip().upper() or None
        # The [AFC_BridgeBox] that made this unit, None for one with its own section.
        self._master: Optional[Any] = None
        # A pool unit (AFC_BridgeBox hot-enroll) is inert until claimed.
        self.pool = config.getboolean("pool", False)
        # Gated to idle and latched once per insertion.
        self.auto_scan = config.getboolean("auto_scan", True)
        # While another lane on the unit is loaded.
        self.insert_pullin = config.getboolean("insert_pullin", True)
        # Binding to an existing spool always happens. Unset, [AFC_RFID]'s setting is used.
        from afc_lib.rfid.config import shared_section
        shared = shared_section(config)
        self.auto_spoolman_create = config.getboolean(
            "auto_spoolman_create",
            shared.getboolean("auto_spoolman_create", False) if shared is not None else False)
        self.sync_measured_to_spoolman = config.getboolean("sync_measured_to_spoolman", True)
        # The dense statu-0F poll, as the printer does.
        self.ht_0f_hold = config.getboolean("ht_0f_hold", True)
        # Off by default: the unit pulls filament for 8-25 s.
        self.measure_on_insert = config.getboolean("measure_on_insert", False)
        # Which of BMCU_OFF the section sets, and which a BMCU's firmware read turned off.
        self._options_set = {key for key in BMCU_OFF if config.get(key, None) is not None}
        self._bmcu_off: Set[str] = set()
        # Opt-in: on an AMS 2 Pro it can wedge the controller until AFC_BAMBU_RELINK.
        self.calibrate_on_insert = config.getboolean("calibrate_on_insert", False)
        # The AMS idles its follower when the buffer centers, and re-arming every poll twitches the
        # feeder, so re-select only when the extruder advances.
        self.follow_poll_interval = config.getfloat("follow_poll_interval", 0.1, above=0.0)
        self.follow_min_extrude = config.getfloat("follow_min_extrude", 0.1, above=0.0)
        # False arms the follower only while extruding.
        self.follow_when_loaded = config.getboolean("follow_when_loaded", True)
        # Off by default, as it moves the toolhead unasked.
        self.auto_error_recovery = config.getboolean("auto_error_recovery", False)
        # So an uncleared jam cannot loop and grind filament.
        self.auto_error_recovery_limit = config.getint("auto_error_recovery_limit", 1, minval=0)
        # If units stop answering after a change, restore the previous value.
        self.bus_serial = config.get("bus_serial", "").strip()
        self._auto_recover_armed = False
        # A human pressing resume is the intervention the cap waits for.
        self._auto_resume_count = 0
        # RESUME reloads only while this is set, so an ordinary pause resumes unchanged.
        self._resume_needs_reload = False
        # Whether a BMCU load that failed was already pulled back.
        self._bmcu_reeled = False
        # The lane whose load last failed outside a print, cleared by the next load that arrives.
        self._failed_load_lane = None
        # A latch because the signal is intermittent (see _on_status).
        self._declared_since_fault = False
        # True while auto recovery's own unload+reload runs.
        self._in_auto_recover = False
        # Odometer range seen since the fault was armed, in mm.
        self._odom_lo: Optional[float] = None
        self._odom_hi: Optional[float] = None
        # A separate odometer range for the load.
        self._load_odom_lo: Optional[float] = None
        self._load_odom_hi: Optional[float] = None
        self._load_odom_slot: Optional[int] = None  # the only bay it is read for, None for any
        # Unset: the configured units plus one spare per class.
        self.rollcall_span_boxed = config.getint("rollcall_span_boxed", None, minval=0, maxval=4)
        self.rollcall_span_ht = config.getint("rollcall_span_ht", None, minval=0, maxval=8)
        # Also pauses a print whose filament stops moving while the extruder pushes.
        self.fault_detect = config.getboolean("fault_detect", True)
        self.fault_pause = config.getboolean("fault_pause", True)
        # The bridge streams status many times a second, and an undriven AMS grinds.
        self.link_loss_pause_s = config.getfloat("link_loss_pause_s", 5.0, minval=0.)
        self._fault_seen: int = 0
        self._fault_lane: Any = None
        # Until when the follow-up reports of a stall are ignored.
        self._fault_quiet_until = 0.0
        self._stalled_seen = False
        # The lane whose assist timed out with the buffer nearly full, and until when the unit
        # ignores commands after it.
        self._overfeed_lane: Optional[Any] = None
        self._overfeed_until = 0.0
        # What the checks for a print whose filament stopped moving last saw, and when.
        self._clog_base: Optional[Tuple[float, float]] = None
        self._clog_t: Optional[float] = None
        self._feed_stop_base: Optional[tuple] = None
        self._feed_stop_t: Optional[float] = None
        self.ams_model = config.get("ams_model", "ams2").strip().lower()
        # An unknown model is a typo: refuse it rather than guess an addressing.
        if self.ams_model not in _AMS_MODELS:
            error_str = (f"[{config.get_name()}] ams_model: {self.ams_model!r} is not a "
                         f"known model. Valid: {', '.join(sorted(_AMS_MODELS))}")
            raise config.error(error_str)
        _is_ht = self.ams_model in _HT_MODELS
        _model_heater, self.dry_dev_addr, _dry_default_max = _AMS_MODELS[self.ams_model]
        self.has_heater = config.getboolean("heater", _model_heater)
        if self._is_lite():
            if self.variant == "ams":
                error_str = (f"[{config.get_name()}] variant: ams is a boxed AMS's bus, "
                             f"and ams_model: lite is an AMS Lite. Leave variant out.")
                raise config.error(error_str)
            self.variant = "lite"
        elif self.variant == "lite":
            error_str = (f"[{config.get_name()}] variant: lite is the AMS Lite's bus; "
                         f"set ams_model: lite for an AMS Lite.")
            raise config.error(error_str)
        # Its spring-loaded spool holder takes back only a little, so the filament stops just clear
        # of the sensor and the place the trays' tubes join.
        self.unload_past_sensor = config.getfloat("unload_past_sensor", 30.0, minval=0.0)
        if self._is_lite():
            # combined: every tray through one splitter into one toolhead, past one sensor.
            self.mode = config.get("mode", LITE_MODE_COMBINED).lower().strip()
            if self.mode == LITE_MODE_DIRECT:
                error_str = (f"[{config.get_name()}] mode: direct, one tray per "
                             f"toolhead, is not supported on the AMS Lite yet. Use "
                             f"mode: combined, its trays through one splitter into one toolhead.")
                raise config.error(error_str)
            if self.mode != LITE_MODE_COMBINED:
                error_str = (f"[{config.get_name()}] invalid mode "
                             f"'{self.mode}'. Use '{LITE_MODE_COMBINED}'.")
                raise config.error(error_str)
            # The AMS Lite holds the tray with its motor released the moment the feed stops.
            self.arrival_assist_delay_s = config.getfloat("arrival_assist_delay_s", 0.0, minval=0.0)
            self._check_lite_config(config)
        # Arrays stay SLOTS_PER_UNIT long, but everything user-visible is clamped to unit_slots.
        self.unit_slots = 1 if self.ams_model in _HT_MODELS else SLOTS_PER_UNIT
        self.mc_dev_addr = config.getint("mc_dev_addr", self.dry_dev_addr, minval=0, maxval=0xFFFF)
        self.mc_id_base = config.getint("mc_id_base", 0, minval=0, maxval=0xFF)
        # -1 derives it from mc_id_base and the chain index.
        self.mc_ams_id = config.getint("mc_ams_id", -1, minval=-1, maxval=0xFF)
        self.dry_ams_id = mc_id_for_index(self.ams_index)
        self.dry_max_temp = config.getint("dry_max_temp", _dry_default_max, minval=1,
                                          maxval=DRY_TEMP_HARD_MAX)
        # A second AMS 2 Pro heating off the bus wire collapses the supply and takes the whole bus
        # down (see _bus_supply_conflict).
        self.dry_bus_interlock = config.getboolean("dry_bus_interlock", True)
        self._following_lane: Optional[Any] = None
        # The follower auto-arm stands down while set: its assist-on cancels the retract.
        self._unload_in_progress = False
        self._load_in_progress = False
        # How far a BMCU load had fed where its odometer stopped it short, None when it did not.
        self._bmcu_stop_mm: Optional[float] = None
        # Whether this load of a BMCU began with its tip at home, not where an unload left it.
        self._bmcu_from_home = False
        # What a BMCU with a set pull back pulled back at once, None until it did.
        self._bmcu_set_pull: Optional[float] = None
        # How far back each slot's last unload pulled it, in mm, which its next load feeds again.
        self._bmcu_parked: Dict[int, float] = {}
        # Slots whose filament may be parked from before this start.
        self._bmcu_unsure: Set[int] = set(range(4))
        # What a BMCU was asked to stage each slot to, and what it answered, in mm. It forgets it
        # when it is powered off.
        self._bmcu_stage: Dict[int, Tuple[int, int]] = {}
        # Slots staged less or more than that, by how far past their home, in mm, less than 0 for
        # one moved back from there.
        self._bmcu_out: Dict[int, float] = {}
        # Slots a BMCU still holds in use after their spool ran out, and those whose next spool went
        # in meanwhile. It stages no spool in a slot that it holds.
        self._bmcu_held: Set[int] = set()
        self._bmcu_unstaged: Set[int] = set()
        # Slots without a spool that a BMCU was found not to hold, or let go of.
        self._bmcu_free: Set[int] = set()
        # How far past its home this load of a BMCU began, None when that is not known.
        self._bmcu_load_out: Optional[float] = 0.0
        # How far this load had fed, and how far its buffer was pressed, each time the extruder
        # tried to take it before the buffer was full. None when nothing could tell if it did.
        self._bmcu_tried: Optional[List[Tuple[float, int]]] = None
        # How long the feed could still have run at the last of them, None when it ended by itself.
        self._bmcu_left_s: Optional[float] = None
        # How far the last feed had pressed the buffer when it ended, in percent.
        self._bmcu_end_pct = BMCU_TRY_PCT
        # Whether it is being told, and when to try again after it did not answer.
        self._bmcu_telling = False
        self._bmcu_tell_at = 0.0
        # Where the last pull back ended by the odometer, and where the splitter's switch read
        # empty, None while it sees filament.
        self._bmcu_ended = 0
        self._bmcu_clear_at: Optional[int] = None
        # What the BMCU said of its lanes right before its last pull back, None when unanswered.
        self._bmcu_lanes: Optional[List[LaneStatus]] = None
        # Lanes whose spool ran out (handle_runout).
        self._runout_empty: Set[str] = set()
        # Lanes whose tail is in the path, with the extruder position it is used up at.
        self._tails: Dict[str, Optional[float]] = {}
        self._tail_empty_at: Optional[float] = None
        # Bay to toolhead in mm as the last load measured it, by extruder.
        self._tail_paths: Dict[str, float] = {}
        # Where the extruder was when a spool's end passed its bay's inlet switch, by lane, until it
        # passes the outlet switch too. None once it passed there unseen.
        self._tail_inlet: Dict[str, Optional[float]] = {}
        # Those lanes with a new spool put in before that, which keeps the bay from reading empty.
        self._tail_refilled: Set[str] = set()
        # Extruders with the last bit of a tail above them, where the next load stops short.
        self._tail_ends: Set[str] = set()
        # The load came up behind the end of a tail, so that is what sits in the extruder.
        self._behind_tail = False
        self._load_retried = False
        # The odometer where this load's feed began and at the toolhead sensor, and what a BMCU's
        # read before it.
        self._load_odom_start: Optional[float] = None
        self._load_odom_at_sensor: Optional[float] = None
        self._load_odom_held: Optional[float] = None
        # Whether the load began at the bay, and what is known of the path it measures.
        self._load_full_path = False
        self._path_wait_load = False
        self._path_adopted = False
        # When the buffer said that the filament arrived, and the unit's last finish by then.
        self._arrival_t: Optional[float] = None
        self._arrival_mark: Optional[int] = None
        self._arrival_short_said = False
        # The stall an AMS Lite reported in this load, and how far it had fed by then.
        self._lite_fault_err: Optional[Any] = None
        self._lite_stall_mm: Optional[float] = None
        self._fault_said_this_load = False
        # The lane an unload left half done.
        self._reeled_home_lane: Optional[str] = None
        # The AMS's words for the fault that ended the current load, kept because
        # _ams_declared_fault consumes the sequence.
        self._declared_fault_text = None
        self._reset_dry_state()
        self._follow_last_e: Optional[float] = None
        self._follow_timer = None
        self._detector_timer = None
        self._uid_watch_timer = None
        # Whether unit_uid resolved to a chain index.
        self._id_resolved = False
        self._announce_deferred = False
        self._announce_defer_t0: float = 0.0
        self._announce_defer_warned: bool = False
        self._follow_last_log: float = 0.0
        self._follow_standdown_log: float = 0.0
        self._follow_reassert_last: float = 0.0
        # Whether the lane in a toolhead got its follower back since the last claim, when, and how
        # often that was tried.
        self._loaded_restore_done = False
        self._loaded_restore_at: Optional[float] = None
        self._loaded_restore_tries = 0
        # Off by default: get_status shows them live.
        self.follow_debug_interval = config.getfloat("follow_debug_interval", 0.0, minval=0.0)
        self._follow_last_dbg: Optional[tuple] = None
        # Step -> the last fault logged for it (see _guarded).
        self._faults: Dict[str, str] = {}
        # Set by AFC_BAMBU_FOLLOWER ENABLE=0 to keep the auto-arm off.
        self._follow_manual_off: bool = False
        # A run-out lane whose leftover the follower still pushes after its unload, or None.
        self._runout_drain: Optional[Any] = None
        # A run-out lane still at the toolhead whose hub reads clear.
        self._runout_cleared: Optional[Any] = None
        # Since when that hub, or the one of a leftover being pushed out, reads clear.
        self._runout_hub_clear_t: Optional[float] = None
        # When each bay emptied under a printing lane, until that is confirmed as a runout, and when
        # the inlet switch that started one cleared.
        self._runout_pending: Dict[int, float] = {}
        self._inlet_runout_armed: Dict[int, float] = {}
        # state:0 is the AMS's resting state after an assist, so the follower re-arms only this long
        # after real extrusion, or it would loop and nudge the motor.
        self.follow_rearm_window = config.getfloat("follow_rearm_window", 3.0, above=0.0)
        self._follow_last_demand: float = 0.0
        # Set when a stall pauses the print: re-arming against a jam only grinds the filament.
        self._follow_fault_hold: bool = False
        self._follow_fault_saw_pause: bool = False
        # So a link loss pauses once per outage, not every tick.
        self._link_loss_paused: bool = False
        self._slot_map: Dict[str, int] = {}
        self._bridge: Optional[BambuBridge] = None
        self._tcp_said = False
        # What the bridge was told about a lane in a toolhead, None until it was.
        self._pathload_sent: Optional[int] = None
        self._slots: List[dict] = [{} for _ in range(self.SLOTS_PER_UNIT)]
        self._prev_present: List[bool] = [False] * self.SLOTS_PER_UNIT
        # Bays that read empty while a move could have been the reason: first and last such frame.
        self._empty_in_move: Dict[int, Tuple[float, float]] = {}
        # When each bay's spool last went in.
        self._inserted_at: Dict[int, float] = {}
        # Bays of an AMS Lite that hold a spool put in this session.
        self._lite_fresh: Set[int] = set()
        # The spool set for the next load, kept for the bay a spool went into until it is read.
        self._staged_spool: Dict[int, Any] = {}
        # The scan the unit runs, the bays whose scan waits for its turn and why they want it, and
        # when each bay's last one was sent.
        self._scan_cycle: Optional[_ScanCycle] = None
        self._held_scans: Dict[int, str] = {}
        self._scan_sent: Dict[int, float] = {}
        # Bays whose new spool the bridge did not scan.
        self._insert_skipped: Set[int] = set()
        # The last percent of the unit's narration that was looked at.
        self._percent_t: Optional[float] = None
        # When this slot's scan was commanded.
        self._scan_t0: List[Optional[float]] = [None] * self.SLOTS_PER_UNIT
        # The bay's scan counter at that time, and whether it has moved without a read.
        self._scan_seq0: Dict[int, Optional[int]] = {}
        self._cycle_end_seen: Dict[int, bool] = {}
        # The scan ended with no tag.
        self._scan_notag: List[bool] = [False] * self.SLOTS_PER_UNIT
        # The verdict and the tag of each bay as last logged.
        self._trace_verdict: Dict[int, str] = {}
        self._readout_last: Dict[Any, tuple] = {}
        # Bays whose lane AFC already owns at PREP.
        self._afc_owned: set = set()
        # The bridge polls before PREP restores the var file, so filament data waits for PREP.
        self._prep_seen: bool = False
        # From a live claim until the unit has printed the PREP block it missed at boot.
        self.arriving: bool = False
        # Set once the boot presence baseline is taken, so spools in at boot don't scan.
        self._scan_primed: bool = False
        # Presence answered on this connection, and priming waiting for it.
        self._presence_ok: bool = False
        self._presence_wait_said: bool = False
        self._prime_waiting: bool = False
        self._reread_wait_t0: Optional[float] = None
        # Bays given defaults on this connection: a later tag is a read, not restored state.
        self._defaulted_bays: set = set()
        # Bays that kept their held record at priming.
        self._restored_bays: set = set()
        # Lane records a master handed over with a claim.
        self._held_lanes: Optional[Dict[str, Dict[str, Any]]] = None
        # The spool links those records lost, and the lanes they save as loaded.
        self._dropped_links: Dict[str, str] = {}
        self._toolhead_records: Optional[Set[str]] = None
        # A bridge that had not polled this unit, or a reconnect: re-check scans and presence.
        self._booted_under_us: bool = False
        self._scans_to_check: bool = False
        self._seed_present_seen: bool = False
        # Until a bay scans on this connection, its cached tag is the one the lane was saved from.
        self._scanned_bays: set = set()
        # Bays whose Spoolman lookup went out.
        self._spoolman_latched: set = set()
        # Bays seen occupied, and those seen removed, on this connection.
        self._present_seen: set = set()
        self._removed_bays: set = set()
        self._defaults_due: dict = {}
        # Bays whose insert line already said how to have the spool read.
        self._defaults_quiet: set = set()
        # Bays whose lane such a removal cleared, so the boot hold does not block the next read.
        self._cleared_bays: set = set()
        # slot -> (meas_seq, meas_pct) at removal, handed back if the spool flaps back in.
        self._meas_departed: dict = {}
        # slot -> retry time of an unanswered lookup.
        self._lookup_retry: dict = {}
        self._lookup_refused: dict = {}
        # Bays whose measurement stamp was looked at.
        self._stamp_looked: set = set()
        # Bays whose lookups are match-only (_note_dropped_link).
        self._match_only_bays: Set[int] = set()
        # (measurement counter, percent) of each bay as last seen.
        self._meas_seen: Dict[int, Tuple[int, int]] = {}
        # Bays whose _meas_seen came from that first look, not an apply.
        self._meas_baselined: set = set()
        # What keeps the measurements: the Spoolman delegate, or without one a stand-in that never
        # talks to Spoolman. Made on first use (_measure).
        self._spool_obj: Optional["BambuSpoolman"] = None
        self._meas_obj: Optional["BambuSpoolman"] = None
        self.logo = self._make_logo(error=False)
        self.logo_error = self._make_logo(error=True)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("klippy:disconnect", self._handle_disconnect)
        self.buffer_chip_name = config.get("buffer_chip_name", _BUFFER_CHIP_NAME)
        # True while it is not known which buffer the unit is plumbed behind (see use_buffer).
        self.buffer_assumed: bool = False
        _register_bambu_buffer_chip(self)
        self.gcode = self.printer.lookup_object('gcode')
        # What runs each command that also takes LANE= alone (_register_lane_command).
        self._lane_handlers: Dict[str, Callable[[Any], None]] = {}
        self._register_gcode_commands()
        # The firmware the unit reports, and its model code; read by the AMS firmware manager.
        self.fw_version: Optional[str] = None
        self.fw_model: Optional[str] = None
        # The unit_uid the firmware was read from.
        self._fw_uid: Optional[str] = None
        firmware_manager(self.printer)
        # Unanswered pull back lengths in a row; past PULL_BACK_TRIES the unit is not sent any more.
        self._pull_back_misses = 0
        # The length a BMCU last said it pulls back, which it keeps until it is powered off.
        self._pull_back_held: Optional[int] = None

        # Humidity and chamber temperature on the Mainsail/Fluidd card.
        from afc_lib.bambu.temperature import TemperatureBambu
        from afc_lib.sensors.temperature import register_on_heaters
        pheaters = self.printer.load_object(config, "heaters")
        pheaters.add_sensor_factory("temperature_bambu", TemperatureBambu)
        # Fluidd shows humidity only for sensor types it knows.
        register_on_heaters(pheaters)

    def _register_gcode_commands(self) -> None:
        """
        Register this unit's user-facing g-code commands (mux'd by UNIT=, matching AFC_ACE; the ones
        that act on a lane also take LANE= alone, see _register_lane_command) plus the printer-wide
        AFC_BAMBU_UIDS and AFC_BAMBU_FAULT_RELOAD.
        """
        _register_lane_command(self, "AFC_BAMBU_FOLLOWER", self.cmd_AFC_BAMBU_FOLLOWER,
                               desc=self.cmd_AFC_BAMBU_FOLLOWER_help)
        _register_lane_command(self, "AFC_BAMBU_PRIME", self.cmd_AFC_BAMBU_PRIME,
                               desc=self.cmd_AFC_BAMBU_PRIME_help)
        self.gcode.register_mux_command("AFC_BAMBU_BITE", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_BITE, desc=self.cmd_AFC_BAMBU_BITE_help)
        self.gcode.register_mux_command("AFC_BAMBU_ARRIVAL", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_ARRIVAL,
                                        desc=self.cmd_AFC_BAMBU_ARRIVAL_help)
        _register_lane_command(self, "AFC_BAMBU_RECOVER", self.cmd_AFC_BAMBU_RECOVER,
                               desc=self.cmd_AFC_BAMBU_RECOVER_help)
        self.gcode.register_mux_command("AFC_BAMBU_RELINK", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_RELINK,
                                        desc=self.cmd_AFC_BAMBU_RELINK_help)
        self.gcode.register_mux_command("AFC_BAMBU_SAVEIDS", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_SAVEIDS,
                                        desc=self.cmd_AFC_BAMBU_SAVEIDS_help)
        self.gcode.register_mux_command("AFC_BAMBU_FLASH", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_FLASH,
                                        desc=self.cmd_AFC_BAMBU_FLASH_help)
        _register_lane_command(self, "AFC_BAMBU_SCAN", self.cmd_AFC_BAMBU_SCAN,
                               desc=self.cmd_AFC_BAMBU_SCAN_help, unit_alone=True)
        self.gcode.register_mux_command("AFC_BAMBU_AUTOSCAN", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_AUTOSCAN,
                                        desc=self.cmd_AFC_BAMBU_AUTOSCAN_help)
        # Printer-wide, without UNIT.
        self._register_printer_command("AFC_BAMBU_FAULT_RELOAD", self.cmd_AFC_BAMBU_FAULT_RELOAD,
                                       desc=self.cmd_AFC_BAMBU_FAULT_RELOAD_help)
        self.gcode.register_mux_command("AFC_BAMBU_CLEARFAULT", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_CLEARFAULT,
                                        desc=self.cmd_AFC_BAMBU_CLEARFAULT_help)
        self._register_printer_command("BAMBU_CLEAR", self.cmd_BAMBU_CLEAR,
                                       desc=self.cmd_BAMBU_CLEAR_help)
        _register_lane_command(self, "AFC_BAMBU_REID", self.cmd_AFC_BAMBU_REID,
                               desc=self.cmd_AFC_BAMBU_REID_help)
        _register_lane_command(self, "AFC_BAMBU_CAPSCAN", self.cmd_AFC_BAMBU_CAPSCAN,
                               desc=self.cmd_AFC_BAMBU_CAPSCAN_help)
        _register_lane_command(self, "AFC_BAMBU_FEED", self.cmd_AFC_BAMBU_FEED,
                               desc=self.cmd_AFC_BAMBU_FEED_help)
        self.gcode.register_mux_command("AFC_BAMBU_BUFFER_PROBE", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_BUFFER_PROBE,
                                        desc=self.cmd_AFC_BAMBU_BUFFER_PROBE_help)
        self.gcode.register_mux_command("AFC_BAMBU_VERSION", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_VERSION,
                                        desc=self.cmd_AFC_BAMBU_VERSION_help)
        # Not a gcode_macro: Klipper upper-cases macro names, so Bambu_Heater_Start would collide.
        self.gcode.register_mux_command("AFC_BAMBU_HEATER_START", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_HEATER_START,
                                        desc=self.cmd_AFC_BAMBU_HEATER_START_help)
        self.gcode.register_mux_command("AFC_BAMBU_HEATER_STOP", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_HEATER_STOP,
                                        desc=self.cmd_AFC_BAMBU_HEATER_STOP_help)
        self.gcode.register_mux_command("AFC_BAMBU_SNIFF", "UNIT", self.name,
                                        self.cmd_AFC_BAMBU_SNIFF,
                                        desc=self.cmd_AFC_BAMBU_SNIFF_help)
        # Bus-wide UID list, read off the wire for each unit's `unit_uid`.
        self._register_printer_command("AFC_BAMBU_UIDS", self.cmd_AFC_BAMBU_UIDS,
                                       desc=self.cmd_AFC_BAMBU_UIDS_help)

    def _register_printer_command(self, cmd: str, handler: Callable[[Any], None],
                                  desc: str) -> None:
        """
        Register a command that takes no UNIT=, once for all units of the printer.

        :param cmd: the command name
        :param handler: this unit's handler for it
        :param desc: the command's help text
        """
        try:
            self.gcode.register_command(cmd, handler, desc=desc)
        except error:
            pass                # another unit on this printer registered it

    def _port_bridge(self) -> Any:
        """
        The bridge on this unit's port. A pool unit whose AMS was taken off has no other.

        :return Any: the bridge, or None when the unit has no port
        """
        return self._bridge or _bridge_mod._BRIDGES.get(self.serial_port)

    def _linked_bridge(self, cmd: str, gcmd: Any, board: bool = False) -> Any:
        """
        The bridge a command sends to. A command is refused while its link is down, since the bridge
        drops what it is sent then.

        :param cmd: The command name, for the error text
        :param gcmd: The Klipper GCodeCommand
        :param board: True for a command to the BridgeBox itself, which needs no AMS on this unit
        :return Any: this unit's bridge
        """
        bridge = self._port_bridge() if board else self._bridge
        if (bridge is None
            or not bridge.is_connected()):
            error_str = f"{cmd}: BridgeBox not connected for {self.name}"
            raise gcmd.error(error_str)
        return bridge

    def _gcmd_lane_slot(self, cmd: str, gcmd: Any, lane_name: Optional[str]) -> Tuple[Any, int]:
        """
        Resolve a lane command's LANE to this unit's lane and AMS slot.

        :param cmd: The command name, for the error text
        :param gcmd: The Klipper GCodeCommand
        :param lane_name: The LANE argument
        :return tuple: (lane, slot)
        """
        lane = self.lanes.get(lane_name)
        if lane is None:
            error_str = (f"{cmd}: lane '{lane_name}' not on unit {self.name} "
                         f"(lanes: {', '.join(self.lanes) or 'none'})")
            raise gcmd.error(error_str)
        self._linked_bridge(cmd, gcmd)
        slot = self._slot_of(lane)
        if slot is None:
            error_str = f"{cmd}: {lane_name} is not mapped to an AMS slot"
            raise gcmd.error(error_str)
        return lane, slot

    cmd_AFC_BAMBU_PRIME_help = ("Issue a feeder-only preload (~2s, RFID reader dormant) to pull "
                                "one bay's filament up to the hub -- the motion-only pull-in. "
                                "AFC_BAMBU_PRIME LANE=<lane>")
    def cmd_AFC_BAMBU_PRIME(self, gcmd: Any) -> None:
        """
        Issue a feeder-only preload that pulls one bay's filament up to the hub.

        Usage
        -------
        `AFC_BAMBU_PRIME LANE=<lane>`

        Example
        -------
        ```
        AFC_BAMBU_PRIME LANE=lane1
        ```
        """
        lane_name = gcmd.get("LANE")
        lane, slot = self._gcmd_lane_slot("AFC_BAMBU_PRIME", gcmd, lane_name)
        self._bridge.send({"cmd": "prime", "unit": self.ams_index, "slot": slot})
        gcmd.respond_info(f"AFC_BAMBU_PRIME: sent feeder-only prime (~2s, reader dormant) to "
                          f"{lane_name} (slot {slot}) on {self.name}")

    cmd_AFC_BAMBU_FOLLOWER_help = ("Engage/stop the AMS self-centering follower (mode:4) for a "
                                   "loaded lane. AFC_BAMBU_FOLLOWER LANE=<lane> [ENABLE=1]")
    def cmd_AFC_BAMBU_FOLLOWER(self, gcmd: Any) -> None:
        """
        Engage or stop the AMS self-centering follower for a loaded lane.

        Usage
        -------
        `AFC_BAMBU_FOLLOWER LANE=<lane> [ENABLE=<1 or 0>]`

        Example
        -------
        ```
        AFC_BAMBU_FOLLOWER LANE=lane1 ENABLE=1
        ```
        """
        lane_name = gcmd.get("LANE")
        enable = gcmd.get_int("ENABLE", 1)
        lane, _slot = self._gcmd_lane_slot("AFC_BAMBU_FOLLOWER", gcmd, lane_name)
        if enable:
            self._follow_manual_off = False
            self._follow_fault_hold = False
            self._auto_recover_armed = False
            self._follow_fault_saw_pause = False
            self._engage_follower(lane, gcmd)
            gcmd.respond_info(f"AFC_BAMBU_FOLLOWER: engaged follower (mode:4) for {lane_name} on "
                              f"{self.name}; LED should flash. If it stays solid, the tray did "
                              f"not reach mode:4.")
        else:
            # Latched, or the auto-arm re-engages on the next tick.
            self._follow_manual_off = True
            self._end_runout_drain("AFC_BAMBU_FOLLOWER ENABLE=0", drop=False)
            self.set_feed_assist(lane, False)
            gcmd.respond_info(f"AFC_BAMBU_FOLLOWER: stopped follower for {lane_name} on "
                              f"{self.name}; LED should go solid. Stays off until "
                              f"AFC_BAMBU_FOLLOWER LANE={lane_name} ENABLE=1 or the next load.")

    cmd_AFC_BAMBU_BITE_help = ("Set the extruder BITE taken at the toolhead sensor before the "
                               "follower is armed, in mm (0 = none, advance tool_stn in one go). "
                               "AFC_BAMBU_BITE UNIT=<unit> [MM=<mm>]")
    def cmd_AFC_BAMBU_BITE(self, gcmd: Any) -> None:
        """
        Set the extruder bite in mm taken at the toolhead sensor before the follower is armed.

        MM=0 advances to the tool sensor in one go. Without MM, it reports the current bite. The
        change lasts until a restart.

        Usage
        -------
        `AFC_BAMBU_BITE UNIT=<unit> [MM=<mm>]`

        Example
        -------
        ```
        AFC_BAMBU_BITE UNIT=Bambu_AMS_1 MM=10
        ```
        """
        mm = gcmd.get_float("MM", None, minval=0.0, maxval=50.0)
        if mm is not None:
            self.tool_bite_mm = mm
        gcmd.respond_info(
            f"AFC_BAMBU_BITE {self.name}: bite="
            f"{'OFF (single advance)' if self.tool_bite_mm <= 0 else f'{self.tool_bite_mm:.2f}mm'}"
            f"{'' if mm is None else '  (runtime only -- a restart restores the config value)'}")

    cmd_AFC_BAMBU_ARRIVAL_help = ("Set the delay between the arrival and arming the hold; the "
                                  "printer waits ~4s. Runtime only. AFC_BAMBU_ARRIVAL UNIT=<unit> "
                                  "[ASSIST=<seconds>] [MODE=stop|printer] [BUFFER=<0.3-1.0>]")
    def cmd_AFC_BAMBU_ARRIVAL(self, gcmd: Any) -> None:
        """
        Set how the load hands off once the toolhead sensor trips.

        ASSIST is the longest the load waits for the unit to report it has stopped before arming
        the hold. With no parameters, it reports the current values. Changes last until a restart.

        Usage
        -------
        `AFC_BAMBU_ARRIVAL UNIT=<unit> [ASSIST=<s>] [MODE=<stop or printer>] [BUFFER=<0.3-1.0>]`

        Example
        -------
        ```
        AFC_BAMBU_ARRIVAL UNIT=Bambu_AMS_1 ASSIST=2 MODE=stop BUFFER=0.5
        ```
        """
        delay = gcmd.get_float("ASSIST", None, minval=0.0, maxval=30.0)
        if delay is not None:
            self.arrival_assist_delay_s = delay
        mode = gcmd.get("MODE", None)
        if mode is not None:
            mode = mode.strip().lower()
            if mode not in ("stop", "printer"):
                error_str = f"MODE={mode} is not stop or printer"
                raise gcmd.error(error_str)
            self.arrival_handoff = mode
        buf = gcmd.get_float("BUFFER", None, minval=0.3, maxval=1.0)
        if buf is not None:
            self.arrival_buffer = buf
        changed = (delay is not None
                   or mode is not None
                   or buf is not None)
        note = "  (runtime only)" if changed else ""
        gcmd.respond_info(f"AFC_BAMBU_ARRIVAL {self.name}: "
                          f"assist-delay={self.arrival_assist_delay_s:.2f}s "
                          f"(the printer waits ~4s), handoff={self.arrival_handoff}, "
                          f"buffer={self.arrival_buffer:.2f}{note}")

    cmd_AFC_BAMBU_RECOVER_help = ("Recover a stuck/failed load: relink the AMS, stop motion, reel "
                                  "the lane's filament back to the bay, and reset its state. "
                                  "AFC_BAMBU_RECOVER LANE=<lane>")
    def cmd_AFC_BAMBU_RECOVER(self, gcmd: Any) -> None:
        """
        Recover a stuck or failed load: stop motion, reel the lane's filament back to the bay, and
        reset its state so AFC is no longer mid-operation.

        Usage
        -------
        `AFC_BAMBU_RECOVER LANE=<lane>`

        Example
        -------
        ```
        AFC_BAMBU_RECOVER LANE=lane1
        ```
        """
        lane_name = gcmd.get("LANE")
        lane, _slot = self._gcmd_lane_slot("AFC_BAMBU_RECOVER", gcmd, lane_name)
        gcmd.respond_info(f"AFC_BAMBU_RECOVER: stopping and reeling {lane_name} back to the bay...")
        self._recover_to_bay(lane, gcmd)
        gcmd.respond_info(f"AFC_BAMBU_RECOVER: {lane_name} reset. If a load still stalls the "
                          f"feeder, the bay filament tip is jammed -- open the AMS, trim the "
                          f"tip, and reinsert.")

    cmd_AFC_BAMBU_SAVEIDS_help = ("Commit the configured unit_uids to the BridgeBox and restart "
                                  "onto them, so a config change takes effect now instead of at "
                                  "the next power-up. AFC_BAMBU_SAVEIDS UNIT=<unit> [RESET=0] "
                                  "[RESTART=0]. Never during a print.")
    def cmd_AFC_BAMBU_SAVEIDS(self, gcmd: Any) -> None:
        """
        Commit the configured unit_uids to the bridge and restart onto them, so a config change
        takes effect now instead of at the next power-up.

        WIPE=1 erases the saved IDs instead, so the next power-up enrolls units in announce order.
        Refused during a print.

        Usage
        -------
        `AFC_BAMBU_SAVEIDS UNIT=<unit> [RESET=<1 or 0>] [RESTART=<1 or 0>] [WIPE=<0 or 1>]`

        Example
        -------
        ```
        AFC_BAMBU_SAVEIDS UNIT=Bambu_AMS_1
        ```
        """
        do_reset = gcmd.get_int("RESET", 1) != 0
        do_restart = gcmd.get_int("RESTART", 1) != 0
        do_wipe = gcmd.get_int("WIPE", 0) != 0
        # This drops the bus and restarts the host.
        _refuse_while_printing(self.printer, self.afc.reactor, gcmd, "AFC_BAMBU_SAVEIDS")
        bridge = self._linked_bridge("AFC_BAMBU_SAVEIDS", gcmd, board=True)
        with bridge._lock:
            bridge._last_idsave = None
        if do_wipe:
            # Erase: the next power-up enrolls from announce order.
            bridge.send({"cmd": "idwipe"})
        elif not self._send_bindings(bridge):
            error_str = "AFC_BAMBU_SAVEIDS: no unit on this BridgeBox has a unit_uid to save"
            raise gcmd.error(error_str)
        # reactor.pause yields, so the wait does not hold the reactor.
        reactor = self.afc.reactor
        end = reactor.monotonic() + 5.0
        got = None
        while reactor.monotonic() < end:
            with bridge._lock:
                got = bridge._last_idsave
            if got is not None:
                break
            reactor.pause(reactor.monotonic() + 0.05)
        if got is None:
            error_str = ("AFC_BAMBU_SAVEIDS: the BridgeBox did not answer, so it was not "
                         "restarted. Run the command again")
            raise gcmd.error(error_str)
        state, n = got[0], got[1]
        if state == "failed":
            error_str = ("AFC_BAMBU_SAVEIDS: the BridgeBox could not store the identities, so it "
                         "was not restarted. It keeps numbering its units in the order they "
                         "announce themselves")
            raise gcmd.error(error_str)
        self.gcode.respond_info(
            f"AFC_BAMBU_SAVEIDS: {n} unit identities "
            + {"written": "stored", "wiped": "ERASED"}.get(state,
                                                           "already stored"))
        if not do_reset:
            self.gcode.respond_info("AFC_BAMBU_SAVEIDS: RESET=0 -- they take effect at the next "
                                    "power-up.")
            return
        bridge.send({"cmd": "reset"})
        if not do_restart:
            self.gcode.respond_info("AFC_BAMBU_SAVEIDS: the BridgeBox restarts onto the stored "
                                    "identities and connects again by itself.")
            return
        self.gcode.respond_info("AFC_BAMBU_SAVEIDS: the BridgeBox restarts onto the stored "
                                "identities, and Klipper restarts with it.")
        self.afc.run_script("FIRMWARE_RESTART", gcmd)

    def _resolve_uf2(self, name: str) -> str:
        """
        Turn a FILE= value into a path, keeping a relative one inside the printer's config
        directory.

        :param name: The FILE= value
        :return str: Absolute path to the image
        """
        if os.path.isabs(name):
            return name
        cfg_dir = os.path.dirname(self.printer.get_start_args().get("config_file") or "")
        if not cfg_dir:
            cfg_dir = os.path.expanduser("~/printer_data/config")
        full = os.path.normpath(os.path.join(cfg_dir, name))
        if not full.startswith(os.path.normpath(cfg_dir) + os.sep):
            error_str = f"{name} is outside the config directory"
            raise ValueError(error_str)
        return full

    def _wait_fw(self, bridge: Any, timeout: float, skip: tuple = ()) -> tuple:
        """
        Wait for the bridge's next {"evt":"fw"} line.

        :param bridge: The bridge transport
        :param timeout: Seconds to wait
        :param skip: States to keep waiting through, such as the sha_ok that comes before sig_ok
        :return tuple: (state, detail); state is "" when nothing arrived
        """
        reactor = self.afc.reactor
        end = reactor.monotonic() + timeout
        while reactor.monotonic() < end:
            with bridge._lock:
                got = bridge._last_fw
            if (got is not None
                and got[0]
                and got[0] not in skip):
                return got
            reactor.pause(reactor.monotonic() + 0.02)
        return ("", "no answer")

    cmd_AFC_BAMBU_FLASH_help = ("Update the BridgeBox's own firmware over the link Klipper already "
                                "holds, from an image and its .manifest.json. AFC_BAMBU_FLASH "
                                "UNIT=<unit> FILE=<signed_c3.bin> [APPLY=0], or ABORT=1 to drop a "
                                "stuck transfer. Never during a print.")
    def cmd_AFC_BAMBU_FLASH(self, gcmd: Any) -> None:
        """
        Update the BridgeBox's own firmware over the link it already uses.

        FILE is the image, with its .manifest.json beside it. APPLY=0 sends it and leaves the
        running firmware as it is. ABORT=1 drops a transfer that is stuck. Refused during a print.

        Usage
        -------
        `AFC_BAMBU_FLASH UNIT=<unit> FILE=<file> [APPLY=<1 or 0>]`
        `AFC_BAMBU_FLASH UNIT=<unit> ABORT=1`

        Example
        -------
        ```
        AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 FILE=signed_s3.bin
        ```
        """
        if gcmd.get_int("ABORT", 0):
            self._linked_bridge("AFC_BAMBU_FLASH", gcmd, board=True).send({"cmd": "fwabort"})
            gcmd.respond_info("AFC_BAMBU_FLASH: sent fwabort; any staged transfer is dropped")
            return

        name = gcmd.get("FILE")
        do_apply = gcmd.get_int("APPLY", 1) != 0
        # The write stops the bus for a second or two, then reboots the master.
        _refuse_while_printing(self.printer, self.afc.reactor, gcmd, "AFC_BAMBU_FLASH")
        bridge = self._linked_bridge("AFC_BAMBU_FLASH", gcmd, board=True)

        try:
            path = self._resolve_uf2(name)
            with open(path, "rb") as fh:
                img, img_chip = firmware_image(fh.read())
            manifest = manifest_commands(f"{path}.manifest.json", img)
        except (OSError, ValueError) as e:
            error_str = f"AFC_BAMBU_FLASH: {e}"
            raise gcmd.error(error_str)

        # An image for another chip bricks the board.
        chip = bridge.chip()
        if chip is None:
            bridge.request_info()
            error_str = ("AFC_BAMBU_FLASH: the BridgeBox has not said which chip it has yet; try "
                         "again in a few seconds")
            raise gcmd.error(error_str)
        if img_chip != chip:
            error_str = (f"AFC_BAMBU_FLASH: the image is for {img_chip or 'no named chip'}, the "
                         f"BridgeBox is {chip}")
            raise gcmd.error(error_str)

        crc = zlib.crc32(img) & 0xFFFFFFFF
        self.gcode.respond_info(f"AFC_BAMBU_FLASH: {os.path.basename(path)} -> {len(img)} bytes, "
                                f"crc 0x{crc:08X}")

        # The manifest goes first, so the bridge refuses fwapply for an unsigned image.
        with bridge._lock:
            bridge._last_fw = None
        for cmd in manifest:
            bridge.send(cmd)
        # Consumed here so the fwbegin wait does not read a stale sig_ok.
        got = self._wait_fw(bridge, 5.0, skip=("sha_ok",))
        if got[0] != "sig_ok":
            error_str = (f"AFC_BAMBU_FLASH: the BridgeBox rejected the "
                         f"manifest ({got[0] or 'silence'}: {got[1]})")
            raise gcmd.error(error_str)
        self.gcode.respond_info(f"AFC_BAMBU_FLASH: signed manifest v{manifest[1]['ver']} accepted")

        # The port is exclusive until the finally: any other send would land inside the image.
        reactor = self.afc.reactor
        bridge._fw_raw = True
        try:
            with bridge._lock:
                bridge._last_fw = None
            bridge.send({"cmd": "fwbegin", "len": len(img), "crc": crc})
            got = self._wait_fw(bridge, 5.0)
            if got[0] != "ready":
                error_str = (f"AFC_BAMBU_FLASH: the BridgeBox would not start "
                             f"({got[0] or 'silence'}: {got[1]}); nothing was changed")
                raise gcmd.error(error_str)

            # Paced so the reactor keeps running.
            with bridge._lock:
                bridge._last_fw = None
            chunk = 1024
            for i in range(0, len(img), chunk):
                if not bridge.write_raw(img[i:i + chunk]):
                    error_str = ("AFC_BAMBU_FLASH: the link died mid-transfer; the "
                                 "BridgeBox discards a partial image, so nothing was changed")
                    raise gcmd.error(error_str)
                reactor.pause(reactor.monotonic() + 0.002)

            got = self._wait_fw(bridge, 30.0)
            if got[0] != "crc_ok":
                error_str = (f"AFC_BAMBU_FLASH: the image did not verify "
                             f"({got[0] or 'silence'}: {got[1]}); nothing was changed")
                raise gcmd.error(error_str)
        finally:
            bridge._fw_raw = False

        if not do_apply:
            bridge.send({"cmd": "fwabort"})
            self.gcode.respond_info("AFC_BAMBU_FLASH: APPLY=0 -- the image transferred and "
                                    "verified, and was then discarded. The BridgeBox is still "
                                    "running what it was running.")
            return

        with bridge._lock:
            bridge._last_fw = None
        bridge.send({"cmd": "fwapply"})
        got = self._wait_fw(bridge, 5.0)
        # Silence is normal after an apply, since the board reboots.
        if (got[0]
            and got[0] != "applying"):
            error_str = (f"AFC_BAMBU_FLASH: the BridgeBox refused the image "
                         f"({got[0]}: {got[1]}); nothing was changed")
            raise gcmd.error(error_str)
        if not got[0]:
            self.gcode.respond_info("AFC_BAMBU_FLASH: apply sent; the BridgeBox stopped "
                                    "answering without confirming. That is the NORMAL outcome -- "
                                    "it reboots into the new image before its reply can land. NOT "
                                    "confirmed either way here: check the firmware line once the "
                                    "link is back (AFC_BAMBU_UIDS, or the info REPLY in the log).")
            return
        self.gcode.respond_info("AFC_BAMBU_FLASH: the BridgeBox is writing its own flash and "
                                "will reboot. The link drops for a few seconds; AFC_BAMBU_UIDS "
                                "shows the new build once it is back.")

    cmd_AFC_BAMBU_RELINK_help = ("Force an AMS relink / error-recovery reset (deregister + "
                                 "re-register) to clear a TIMEOUT/error state without a power "
                                 "cycle. AFC_BAMBU_RELINK UNIT=<unit>")
    def cmd_AFC_BAMBU_RELINK(self, gcmd: Any) -> None:
        """
        Force an AMS relink and error-recovery reset to clear a timeout or error state without a
        power cycle.

        Usage
        -------
        `AFC_BAMBU_RELINK UNIT=<unit>`

        Example
        -------
        ```
        AFC_BAMBU_RELINK UNIT=Bambu_AMS_1
        ```
        """
        self._linked_bridge("AFC_BAMBU_RELINK", gcmd)
        self.relink()
        gcmd.respond_info(f"AFC_BAMBU_RELINK: sent AMS relink/reset for {self.name}.")

    cmd_AFC_BAMBU_FEED_help = "Feed a set length from a lane's slot. AFC_BAMBU_FEED LANE= [MM=20]"
    def cmd_AFC_BAMBU_FEED(self, gcmd: Any) -> None:
        """
        Feed a set length from a lane's slot toward the toolhead, and stop it there.

        Usage
        -------
        `AFC_BAMBU_FEED LANE=<lane> [MM=<mm>]`

        Example
        -------
        ```
        AFC_BAMBU_FEED LANE=lane1 MM=20
        ```
        """
        lane_name = gcmd.get("LANE")
        mm = gcmd.get_float("MM", 20.0, minval=1.0, maxval=200.0)
        lane, _slot = self._gcmd_lane_slot("AFC_BAMBU_FEED", gcmd, lane_name)
        self.lane_move(lane, mm)
        gcmd.respond_info(f"AFC_BAMBU_FEED: fed {lane_name} on {self.name} {mm:.0f}mm.")

    cmd_AFC_BAMBU_AUTOSCAN_help = ("Turn this unit's insert-edge tag scan on/off at runtime. "
                                   "AFC_BAMBU_AUTOSCAN UNIT=<unit> ON=<0|1>")
    def cmd_AFC_BAMBU_AUTOSCAN(self, gcmd: Any) -> None:
        """
        Turn this unit's insert-edge tag scan on or off at runtime.

        Usage
        -------
        `AFC_BAMBU_AUTOSCAN UNIT=<unit> [ON=<1 or 0>]`

        Example
        -------
        ```
        AFC_BAMBU_AUTOSCAN UNIT=Bambu_AMS_1 ON=0
        ```
        """
        on = gcmd.get_int("ON", 1, minval=0, maxval=1)
        self.auto_scan = bool(on)
        gcmd.respond_info(f"AFC_BAMBU_AUTOSCAN: {self.name} insert-edge scan "
                          f"{'ON' if on else 'OFF -- the AMS is left to run its own sequence'}")

    cmd_AFC_BAMBU_FAULT_RELOAD_help = ("Reload whichever lane a Bambu AMS fault emptied, on any "
                                       "unit -- it finds the one holding the fault. Outside a "
                                       "print it retries the last failed load. Safe to call when "
                                       "nothing is wrong: it returns silently. "
                                       "AFC_BAMBU_FAULT_RELOAD")
    def cmd_AFC_BAMBU_FAULT_RELOAD(self, gcmd: Any) -> None:
        """
        Reload whichever lane a Bambu AMS fault emptied, on any unit.

        Outside a print it retries the last failed load. When nothing is wrong it returns silently.

        Usage
        -------
        `AFC_BAMBU_FAULT_RELOAD`

        Example
        -------
        ```
        AFC_BAMBU_FAULT_RELOAD
        ```
        """
        try:
            if self._retry_failed_load(gcmd):
                return
            self._reload_before_resume(gcmd)
        except self.printer.command_error:
            raise
        except Exception as e:
            self.logger.warning(f"{self.name}: reload-after-fault check failed "
                                f"({e}); resuming anyway. If the toolhead is empty, pause and "
                                f"load the lane by hand.")
            self.logger.debug(f"{self.name}: the reload after a fault",
                              traceback=traceback.format_exc())

    def _retry_failed_load(self, gcmd: Any) -> bool:
        """
        Load again the lane whose load last failed outside a print.

        :param gcmd: The Klipper GCodeCommand (for operator-facing output)
        :return bool: True if there was a failed load to retry
        """
        if self.afc.function.in_print():
            return False
        for unit in self._bambu_units():
            lane = unit._failed_load_lane
            if lane is None:
                continue
            if lane.tool_loaded:
                unit._failed_load_lane = None
                return True
            # Kept until a load arrives, so a retry AFC refuses can be run again.
            gcmd.respond_info(f"{unit.name}: retrying the load of {lane.name}...")
            self.afc.run_script(f"CHANGE_TOOL LANE={lane.name}", gcmd)
            return True
        return False

    def _reload_before_resume(self, gcmd: Any) -> None:
        """
        Reload the faulted lane, or explain why the print must stay paused.

        :param gcmd: The Klipper GCodeCommand (for operator-facing output)
        :raises gcmd.error: if the reload did not take
        """
        if not self.afc.function.is_paused():
            return
        # A manual resume restores the full auto_error_recovery_limit budget.
        units = self._bambu_units()
        if not any(unit._in_auto_recover for unit in units):
            for unit in units:
                unit._auto_resume_count = 0
        unit, lane = self._resume_reload_target()
        if lane is None:
            return
        if lane.tool_loaded:
            unit._resume_needs_reload = False
            return
        gcmd.respond_info(f"{unit.name}: reloading {lane.name} before resuming (a Bambu fault "
                          f"left the toolhead empty)...")
        self.afc.run_script(f"CHANGE_TOOL LANE={lane.name}", gcmd)
        if not lane.tool_loaded:
            error_str = (f"{unit.name}: {lane.name} did NOT reload -- the toolhead is empty, "
                         f"so the print stays PAUSED. Clear the jam and resume again.")
            raise gcmd.error(error_str)
        unit._resume_needs_reload = False
        unit._auto_recover_armed = False

    def _resume_reload_target(self) -> tuple:
        """
        Find the (unit, lane) a resume should reload, or (None, None).

        :return tuple: (unit, lane) or (None, None) if no reload is pending
        """
        for unit in self._bambu_units():
            if not unit._resume_needs_reload:
                continue
            if unit._fault_lane is not None:
                return unit, unit._fault_lane
            # The fault latch cleared its lane but the reload is still owed.
            if self.afc.current in unit.lanes:
                return unit, unit.lanes[self.afc.current]
        return None, None

    def _bambu_units(self) -> list:
        """
        Every [AFC_BambuAMS] unit on this printer, self first.

        :return list: the Bambu units, self first, no duplicates
        """
        units = [self]
        for lane in self.afc.lanes.values():
            unit = lane.unit_obj
            if (isinstance(unit, type(self))
                and unit not in units):
                units.append(unit)
        return units

    cmd_AFC_BAMBU_CLEARFAULT_help = ("Stream the printer's 0E clear at a parked unit for ~2s, then "
                                     "report whether it actually left its fault. An ATTEMPT -- it "
                                     "fails if the jam is still there. AFC_BAMBU_CLEARFAULT "
                                     "UNIT=<unit>")
    def cmd_AFC_BAMBU_CLEARFAULT(self, gcmd: Any) -> None:
        """
        Stream the printer's fault clear at a parked unit for about 2 seconds, then report whether
        it left its fault.

        Usage
        -------
        `AFC_BAMBU_CLEARFAULT UNIT=<unit>`

        Example
        -------
        ```
        AFC_BAMBU_CLEARFAULT UNIT=Bambu_AMS_1
        ```
        """
        self._linked_bridge("AFC_BAMBU_CLEARFAULT", gcmd)
        self._clear_fault(gcmd, "AFC_BAMBU_CLEARFAULT")

    cmd_BAMBU_CLEAR_help = ("Clear the fault on every Bambu unit that reports one, or on one unit "
                            "or lane's unit: BAMBU_CLEAR [UNIT=<unit>] [LANE=<lane>]")
    def cmd_BAMBU_CLEAR(self, gcmd: Any) -> None:
        """
        Clear the fault on every Bambu unit that reports one, or on one unit or a lane's unit.

        Usage
        -------
        `BAMBU_CLEAR [UNIT=<unit>] [LANE=<lane>]`

        Example
        -------
        ```
        BAMBU_CLEAR UNIT=Bambu_AMS_1
        ```
        """
        units = self._bambu_units()
        lane_name = gcmd.get("LANE", None)
        unit_name = gcmd.get("UNIT", None)
        if lane_name is not None:
            lane = self.afc.lanes.get(lane_name)
            unit = lane.unit_obj if lane is not None else None
            if unit not in units:
                error_str = f"BAMBU_CLEAR: {lane_name} is not a lane on a Bambu unit"
                raise gcmd.error(error_str)
            unit_name = unit.name
        if unit_name is not None:
            units = [unit for unit in units if unit.name == unit_name]
            if not units:
                error_str = f"BAMBU_CLEAR: no Bambu unit named {unit_name}"
                raise gcmd.error(error_str)
        else:
            units = [unit for unit in units
                     if (unit._bridge is not None
                         and unit._unit_state(unit._bridge.latest_status())
                         in unit.AMS_STATES_FAULTED)]
            if not units:
                gcmd.respond_info("BAMBU_CLEAR: no Bambu unit reports a fault.")
                return
        for unit in units:
            if (unit._bridge is None
                or not unit._bridge.is_connected()):
                gcmd.respond_info(f"BAMBU_CLEAR: {unit.name}: BridgeBox not connected")
                continue
            unit._clear_fault(gcmd, "BAMBU_CLEAR")

    def _clear_fault(self, gcmd: Any, command: str) -> None:
        """
        Stream the clear at this unit, then report whether it left its fault.

        :param gcmd: The Klipper GCodeCommand the verdict is reported on
        :param command: the command name the verdict starts with
        """
        before = self._unit_state(self._bridge.latest_status())
        # Addressed, or the clear goes to whichever unit was last fed or selected.
        self._bridge.send({"cmd": "clearfault", "unit": int(self.ams_index)})
        # The burst is ~2 s, plus time for the state to settle.
        self.afc.reactor.pause(self.afc.reactor.monotonic() + 2.6)
        after = self._unit_state(self._bridge.latest_status())
        if after in self.AMS_STATES_FAULTED:
            gcmd.respond_info(f"{command}: {self.name}: STILL FAULTED (state {after}). "
                              f"The unit will not accept a fresh operation while the jam is "
                              f"there -- relieve the pressure (the buffer coming off the "
                              f"floor is the sign) and run this again.")
            return
        # A unit not faulted before the burst is not reported as cleared.
        if before not in self.AMS_STATES_FAULTED:
            gcmd.respond_info(f"{command}: {self.name}: nothing to clear -- the "
                              f"unit was not in a fault state before the burst (state "
                              f"{before}) and is not now ({after}). The clear was still sent "
                              f"to unit {self.ams_index}. If its LEDs are red, "
                              f"the cause is not a parked feeder: try AFC_BAMBU_RELINK "
                              f"UNIT={self.name}, which re-registers the unit without a power "
                              f"cycle.")
            return
        gcmd.respond_info(f"{command}: {self.name}: cleared (state {before} -> "
                          f"{after}); the unit accepted the operation and left its park.")

    cmd_AFC_BAMBU_BUFFER_PROBE_help = ("Dump the raw AMS motion reply + buffer decode state. "
                                       "AFC_BAMBU_BUFFER_PROBE UNIT=<unit>")
    def cmd_AFC_BAMBU_BUFFER_PROBE(self, gcmd: Any) -> None:
        """
        Dump the AMS's raw motion reply and the buffer decode's own state.

        Usage
        -------
        `AFC_BAMBU_BUFFER_PROBE UNIT=<unit>`

        Example
        -------
        ```
        AFC_BAMBU_BUFFER_PROBE UNIT=Bambu_AMS_1
        ```
        """
        bridge = self._linked_bridge("AFC_BAMBU_BUFFER_PROBE", gcmd)
        bridge.send({"cmd": "reply"})
        self.afc.reactor.pause(self.afc.reactor.monotonic() + 0.3)
        latest = bridge.latest_status() or {}
        with bridge._lock:
            frame = bridge._last_raw_reply
        ack = bridge.mcaddr_ack(self.ams_index)
        own = self._buffer_frame(latest)
        if own is latest:
            own = None
        gcmd.respond_info(
            f"{self.name}: buff={latest.get('buff')} raw={latest.get('buffraw')} "
            f"replylen={latest.get('bufflen')} reads={latest.get('buffn')} "
            # This unit's own; buff above is the last unit heard.
            f"unit_buff={own.get('buff') if own else None} "
            f"unit_raw={own.get('buffraw') if own else None} "
            f"fstate={latest.get('fstate')} fstate_reads={latest.get('fstaten')} "
            # Per-unit; fstate above is bus-wide, so the two can disagree.
            f"arm_acked={self._follow_arm_acked(latest)} "
            # polls = drain requests, frames = narration replies, texts = replies with text.
            f"dbg_polls={latest.get('dbgpolls')} "
            f"dbg_frames={latest.get('dbgframes')} "
            f"dbg_texts={latest.get('dbgtexts')} "
            f"dbg_cut={latest.get('dbgtrunc')} "
            # Without the MC-address announce the drain polls 0x0700 and never asks an HT at 0x1800.
            f"mcack={'none' if ack is None else f'0x{ack:04X}'} "
            # buff_pos is the live position.
            f"tube_len={self.measured_path_mm()} "
            # The unit's end-of-feed length, the second source for the bowden length.
            f"dw_len={self._dw_len_str()} "
            f"bowden={self.afc_bowden_length:.0f} "
            f"buff_pos={bridge.last_buff_pos()} "
            f"refill={bridge.last_buff_refill()}")
        gcmd.respond_info(f"{self.name}: frame={frame or '(none)'}")

    cmd_AFC_BAMBU_VERSION_help = ("Ask an AMS for its firmware version and board and print them. "
                                  "AFC_BAMBU_VERSION UNIT=<unit>")
    def cmd_AFC_BAMBU_VERSION(self, gcmd: Any) -> None:
        """
        Ask the unit for its firmware version and board, and print them.

        Usage
        -------
        `AFC_BAMBU_VERSION UNIT=<unit>`

        Example
        -------
        ```
        AFC_BAMBU_VERSION UNIT=Bambu_AMS_1
        ```
        """
        bridge = self._linked_bridge("AFC_BAMBU_VERSION", gcmd)
        ams_id = mc_id_for_index(self.ams_index)
        with bridge._lock:
            bridge._last_raw_reply = ""
        bridge.send({"cmd": "raw", "hex": version_query(ams_id), "us": 100000})
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + 3.0
        got = None
        while (got is None
               and reactor.monotonic() < deadline):
            reactor.pause(reactor.monotonic() + 0.1)
            with bridge._lock:
                rx = bridge._last_raw_reply
            got = version_answer(rx, ams_id)
        if got is None:
            gcmd.respond_info(f"{self.name}: no answer to the version query (bus id "
                              f"0x{ams_id:02x})")
            return
        self.take_firmware(*got)
        gcmd.respond_info(f"{self.name}: {model_name(*got)} ({got[1]}) "
                          f"firmware {got[0]}, bus id 0x{ams_id:02x}")

    def take_firmware(self, version: str, model: str) -> None:
        """
        Keep this unit's answer to the version query, and give the unit the defaults it calls for.

        :param version: the version it answered, such as 11.00.00.01
        :param model: the model code it answered
        """
        self.fw_version, self.fw_model = version, model
        self._fw_uid = self.unit_uid
        if self._is_bmcu():
            # Its bays may have been read before it was known to be one.
            self._read_slots((self._bridge.latest_status() if self._bridge else None) or {})
        if not self._firmware_defaults():
            return
        bridge = self._bridge
        if (bridge is None
            or (self.unit_uid
                and not self._id_resolved)):
            return
        bridge.send({"cmd": "capen", "unit": self.ams_index,
                     "on": 1 if self.measure_on_insert else 0})

    def _read_slots(self, obj: dict) -> None:
        """
        Keep this unit's bays from a bridge status frame.

        :param obj: the frame
        """
        for entry in obj.get("slots") or []:
            if entry.get("unit", 0) != self.ams_index:
                continue
            info = bridge_slot_to_info(self._slot_entry(entry))
            idx = info.get("index")
            if (isinstance(idx, int)
                and 0 <= idx < self.SLOTS_PER_UNIT):
                self._slots[idx] = info

    def _slot_entry(self, entry: dict) -> dict:
        """
        A bay's entry of a bridge status frame, without its spool when this unit is a BMCU: one
        reads no tag and calls every spool its built-in PETG.

        :param entry: one entry of the frame's 'slots' list
        :return dict: the entry to read
        """
        if not self._is_bmcu():
            return entry
        return {key: value for key, value in entry.items() if key not in SPOOL_FIELDS}

    def _firmware_defaults(self) -> bool:
        """
        Turn the BMCU_OFF options off on a BMCU where the config leaves them to their defaults, and
        back on once the unit is read as anything else.

        :return bool: True when measure_on_insert changed
        """
        was = self.measure_on_insert
        off = self._bmcu_off
        if self._is_bmcu():
            turned = [key for key in BMCU_OFF
                      if getattr(self, key, False)
                      and not self._option_set(key)]
            for key in turned:
                setattr(self, key, False)
                off.add(key)
            if turned:
                self.logger.debug(f"{self.name}: a BMCU, so {' and '.join(turned)} "
                                  f"{'is' if len(turned) == 1 else 'are'} off")
        else:
            for key in off:
                if not self._option_set(key):
                    setattr(self, key, True)
            off.clear()
        return self.measure_on_insert != was

    def _option_set(self, key: str) -> bool:
        """
        Whether the config sets one of this unit's options. A unit an AFC_BridgeBox built takes
        them from its overrides, since the section it built always names some.

        :param key: the option
        :return bool: True when the config sets it
        """
        if self._master is not None:
            return self._master._unit_override(self, self.ams_model, key) is not None
        return key in self._options_set

    def _is_bmcu(self) -> bool:
        """
        Whether this unit is a BMCU: by its answer to the version query, or by its UID until it
        answers, so its bays are never read as a printer's AMS.

        :return bool: True for a BMCU
        """
        version = self.fw_version
        if version is None:
            return is_bmcu_uid(self.unit_uid)
        return is_bmcu(version, self.fw_model)

    @property
    def has_humidity(self) -> bool:
        """
        Whether this unit has a humidity sensor. A BMCU has none and always answers 20%.

        :return bool: False for a BMCU
        """
        return not self._is_bmcu()

    def firmware_target(self) -> Optional[Tuple[Any, int]]:
        """
        The bridge and bus id this unit's firmware version is asked through, while it is online on
        a live link and no unit on that bridge is drying, which deafens the bridge.

        :return tuple: (bridge, bus id), or None when it cannot be asked now
        """
        bridge = self._bridge
        if (bridge is None
            or self.ams_model in _LITE_MODELS
            or not bridge.is_connected()
            or not self._unit_online(bridge.latest_status())):
            return None
        for _name, unit in self.printer.lookup_objects("AFC_BambuAMS"):
            if (unit._bridge is bridge
                and unit._drying):
                return None
        return bridge, mc_id_for_index(self.ams_index)

    def _scan_blocked_by(self, lane: Any) -> Any:
        """
        The lane of this unit in a toolhead that keeps a tag read of this lane's bay from
        running: the read feeds the spool into the unit's path and pulses its follower. An AMS Lite
        reads its tags without moving anything.

        :param lane: an AFC lane of the unit
        :return: the lane in the way, or None
        """
        if self._is_lite():
            return None
        if (lane.tool_loaded
            or lane.status in (AFCLaneState.TOOL_LOADED,
                               AFCLaneState.TOOL_LOADING,
                               AFCLaneState.TOOL_UNLOADING)):
            return lane
        if self._is_ht():
            return None
        return _lane_in_toolhead(self)

    def rfid_scan_command(self, lane: Any) -> Optional[Tuple[str, bool]]:
        """
        AFC_RFID_SCAN's read of one of this unit's bays: AFC_BAMBU_SCAN, which feeds the filament
        past the bay's reader, so not while a lane of the unit is in a toolhead.

        :param lane: an AFC lane of the unit
        :return Optional[tuple]: the command and whether it can run now, None on a BMCU
        """
        if self._is_bmcu():
            return None
        return (f"AFC_BAMBU_SCAN UNIT={self.name} LANE={lane.name}",
                self._scan_blocked_by(lane) is None)

    def _refuse_scan(self, cmd: str, gcmd: Any) -> None:
        """
        Refuse a scan or a spool measurement on a BMCU.

        :param cmd: The command name, for the error text
        :param gcmd: The Klipper GCodeCommand
        """
        if self._is_bmcu():
            error_str = (f"{cmd}: {self.name} is a BMCU, which has no tag reader. Set its spools "
                         f"by hand.")
            raise gcmd.error(error_str)

    def _ask_scans(self, cmd: str, kind: str, lanes: List[Any], gcmd: Any) -> None:
        """
        Scan the spools of lanes for a command, each as soon as the unit can take it.

        :param cmd: The command name, for its texts
        :param kind: SCAN_ASKED to read the tags, SCAN_MEASURE to measure the spools as well
        :param lanes: Lanes of this unit
        :param gcmd: The Klipper GCodeCommand
        """
        for lane in lanes:
            loaded = self._scan_blocked_by(lane)
            if loaded is not None:
                error_str = (f"{cmd}: {lane.name} can't be scanned while {loaded.name} is in a "
                             f"toolhead, because the scan feeds the spool into its path. Unload "
                             f"{loaded.name} first.")
                raise gcmd.error(error_str)
        full = [lane for lane in lanes
                if self._slots[self._slot_map[lane.name]].get("present")]
        if not full:
            error_str = (f"{cmd}: there is no spool in "
                         f"{', '.join(lane.name for lane in lanes) or self.name}")
            raise gcmd.error(error_str)
        started, waiting = [], []
        until = ""
        for lane in full:
            slot = self._slot_map[lane.name]
            self._held_scans[slot] = kind
            waits_for = self._start_held_scan(slot)
            if waits_for is None:
                started.append(lane.name)
            else:
                waiting.append(lane.name)
                until = until or waits_for
        parts = [", ".join(started)] if started else []
        if waiting:
            parts.append(f"{', '.join(waiting)} once {until}")
        gcmd.respond_info(f"{cmd}: scanning {', then '.join(parts)}. Each scan takes up to a "
                          f"minute, and the lane shows what it finds.")

    cmd_AFC_BAMBU_SCAN_help = ("Trigger an RFID/tag scan on demand -- the same read the auto-scan "
                               "runs on a fresh insert. AFC_BAMBU_SCAN LANE=<lane>, or UNIT=<unit> "
                               "alone for every slot on the unit.")
    def cmd_AFC_BAMBU_SCAN(self, gcmd: Any) -> None:
        """
        Read the tag of a spool, as an insert does, and measure the spool where that is on.

        Give LANE for one spool, or UNIT alone for every spool in the unit. A scan the unit cannot
        run yet waits for its turn.

        Usage
        -------
        `AFC_BAMBU_SCAN [LANE=<lane>] [UNIT=<unit>]`

        Example
        -------
        ```
        AFC_BAMBU_SCAN LANE=lane1
        ```
        """
        self._linked_bridge("AFC_BAMBU_SCAN", gcmd)
        self._refuse_scan("AFC_BAMBU_SCAN", gcmd)
        lane_name = gcmd.get("LANE", None)
        if lane_name is None:
            lanes = [self.lanes[name] for name in self._slot_map]
        else:
            lanes = [self._gcmd_lane_slot("AFC_BAMBU_SCAN", gcmd, lane_name)[0]]
        self._ask_scans("AFC_BAMBU_SCAN", SCAN_ASKED, lanes, gcmd)

    def _awaits_percent(self, slot: int) -> bool:
        """
        Whether the unit still owes a bay the percent of the scan it runs.

        :param slot: 0-based AMS slot index on this unit
        :return bool: True until the percent is in or the scan is over
        """
        return (self._scan_in_flight(slot)
                and self._scan_cycle.percent)

    def _send_scan(self, slot: int, kind: str) -> None:
        """
        Send a bay's scan. An AMS HT scans a spool that was just put in by itself.

        :param slot: 0-based AMS slot index on this unit
        :param kind: why the bay is scanned, one of the SCAN_ kinds
        """
        self.logger.debug(f"{self.name}: scanning {self._bay_name(slot)} ({kind})")
        if self._is_lite():
            # Its scan moves nothing and is over at once.
            self.scan(slot)
            return
        self._drop_scan_cycle()
        now = self.reactor.monotonic()
        self._bridge.try_claim_bus(self.name, now)
        self._scan_sent[slot] = now
        self._scan_cycle = _ScanCycle(slot, now, kind,
                                      (self.measure_on_insert
                                       or kind == SCAN_MEASURE))
        if (self._is_ht()
            and kind == SCAN_INSERT):
            return
        self._insert_skipped.discard(slot)
        if (kind == SCAN_MEASURE
            and not self.measure_on_insert
            and self.ams_model != "ams2"):
            # An AMS 2 is told with the command itself.
            self._scan_cycle.switched_on = True
            self._bridge.send({"cmd": "capen", "unit": self.ams_index, "on": 1})
        if self._is_ht():
            self.scan(slot)
        elif (kind in (SCAN_MEASURE, SCAN_AGAIN)
              or (kind != SCAN_ASKED
                  and self.calibrate_on_insert)):
            # The printer's calibrate, which measures a spool the unit knows as well.
            self._bridge.send({"cmd": "cali", "auto": 0 if kind == SCAN_MEASURE else 1,
                               "unit": self.ams_index, "slot": slot})
        else:
            self._bridge.send({"cmd": "capscan", "trig": 1, "ins": 0 if kind == SCAN_ASKED else 1,
                               "unit": self.ams_index, "slot": slot})

    def _drop_scan_cycle(self) -> None:
        """
        Forget the unit's scan, so that it or another unit of the chain can scan.
        """
        cycle, self._scan_cycle = self._scan_cycle, None
        if cycle is None:
            return
        self._bridge.release_bus(self.name)
        if cycle.switched_on:
            self._bridge.send({"cmd": "capen", "unit": self.ams_index, "on": 0})

    def _scan_over(self, cycle: _ScanCycle) -> bool:
        """
        Whether the unit is done with a scan and the bridge takes the next one.

        :param cycle: the scan
        :return bool: True once it does
        """
        now = self.reactor.monotonic()
        if self._bridge.scan_running(now):
            return False
        # Without a sign of it the unit never began.
        return (self._bridge.scan_seen_since(cycle.sent)
                or now - cycle.sent >= self.SCAN_VERDICT_CAP)

    def _end_scan_cycle(self) -> None:
        """
        Let the next scan go out when the unit is done with this one. A new spool that was read
        without being measured is scanned once more.
        """
        cycle = self._scan_cycle
        if cycle is None:
            return
        if cycle.slot in self._insert_skipped:
            # A lane of the chain was on its way to a toolhead, or another unit was scanning.
            self._insert_skipped.discard(cycle.slot)
            self._drop_scan_cycle()
            if self._is_ht():
                # Nothing was sent, so nothing keeps the bay from being scanned.
                del self._scan_sent[cycle.slot]
            self._put_scan_off(cycle.slot)
            return
        if not self._scan_over(cycle):
            return
        slot = cycle.slot
        if (slot is not None
            and cycle.percent):
            # What the unit said is lost with the link, and the bay's record still has it.
            self._take_stamped_percent(slot, self._slots[slot])
        self._drop_scan_cycle()
        if (slot is None
            or not cycle.percent
            or not (cycle.kind == SCAN_MEASURE
                    or self._tag_read(slot))):
            # A unit measures only a spool whose tag it read.
            return
        name = self._bay_name(slot)
        said = self._bridge.last_scan_end(self.dry_dev_addr)
        rst = said["rst"] if (said is not None
                              and said["t"] >= cycle.sent) else 0
        if (cycle.kind in (SCAN_INSERT, SCAN_LATE)
            and self.ams_model in _RETRY_MEASURE_MODELS
            and rst == 0
            and not self._drying):
            self.logger.debug(f"{self.name}: the scan of {name} ended without a measurement, so "
                              f"it is run once more")
            self._held_scans[slot] = SCAN_AGAIN
            return
        msg = (f"{self.name}: {name} was scanned, but the unit did not measure its spool. "
               f"AFC_BAMBU_CAPSCAN LANE={name} tries it again, which often helps with a full "
               f"spool.")
        if cycle.kind in (SCAN_ASKED, SCAN_MEASURE):
            self.logger.info(msg)
        else:
            routine_info(self.logger, msg)

    def _take_narrated_percent(self) -> None:
        """
        Give the bay being scanned the percent the unit said it measured. A unit that did not get
        the chain for its scan is not measured, and the percent is another one's.
        """
        cycle = self._scan_cycle
        if (cycle is None
            or cycle.slot is None
            or not cycle.percent
            or self._bridge.bus_owner() != self.name):
            return
        said = self._bridge.last_cap_measure(self.dry_dev_addr)
        if (said is None
            or said["t"] <= cycle.sent
            or said["t"] == self._percent_t):
            return
        self._percent_t = said["t"]
        if (said["restored"]
            or said["save_tray"] not in (None, cycle.slot)):
            # The unit's own record of the spool before, or of another bay.
            self.logger.debug(f"{self.name}: the {said['pct_raw']}% the unit said is not a "
                              f"measurement of {self._bay_name(cycle.slot)}")
            return
        cycle.percent = False
        self._adopt_measured_remain(cycle.slot, said["pct_raw"], "capscan", seq=said["t"])

    def _bay_name(self, slot: int) -> str:
        """
        What to call a bay in a message.

        :param slot: 0-based AMS slot index on this unit
        :return str: the name of its lane, or its number when it has none
        """
        lane = self._lane_for_slot(slot)
        return lane.name if lane is not None else f"slot {slot}"

    def _scan_waits_for(self, slot: int) -> Optional[str]:
        """
        What a bay's scan has to wait for. The bridge scans one bay of the chain at a time.

        :param slot: 0-based AMS slot index on this unit
        :return Optional[str]: the end of a sentence with "once", None when nothing is in its way
        """
        if self._afc_motion_busy():
            return "AFC is done moving filament"
        if self._is_lite():
            return None
        now = self.reactor.monotonic()
        cycle = self._scan_cycle
        if (cycle is not None
            and cycle.slot is not None):
            return f"the scan of {self._bay_name(cycle.slot)} is over"
        if (cycle is not None
            or self._bridge.bus_taken(self.name, now)):
            return f"{self._bridge.bus_owner() or 'another unit'} is done with its scan"
        if (slot in self._scan_sent
            and now - self._scan_sent[slot] < self.SCAN_AGAIN_S):
            return "a minute has passed since its last scan"
        return None

    def _start_held_scan(self, slot: int) -> Optional[str]:
        """
        Start the scan a bay waits for, if nothing is in its way. A new spool's scan is put off
        while a lane is in a toolhead or a print runs.

        :param slot: 0-based AMS slot index on this unit
        :return Optional[str]: what it still waits for, as _scan_waits_for says it, or None
        """
        kind = self._held_scans[slot]
        blocked = (self._scan_blocked_by(self._lane_for_slot(slot)) is not None
                   or (kind != SCAN_ASKED
                       and self._print_running())
                   or (kind not in (SCAN_ASKED, SCAN_MEASURE)
                       and self._chain_lane_in_toolhead() is not None))
        if blocked:
            if kind == SCAN_INSERT:
                self._put_scan_off(slot)
            elif kind == SCAN_AGAIN:
                del self._held_scans[slot]
            return None
        waits_for = self._scan_waits_for(slot)
        if waits_for is None:
            del self._held_scans[slot]
            self._start_tag_scan(slot, kind)
        return waits_for

    cmd_AFC_BAMBU_REID_help = ("Send the printer menu's 're-identify' to one bay and nothing else. "
                               "On a boxed AMS this is the SECOND tag detection, without which the "
                               "unit cannot measure the spool. AFC_BAMBU_REID LANE=<lane>")
    def cmd_AFC_BAMBU_REID(self, gcmd: Any) -> None:
        """
        Send the printer's re-identify to one bay, on its own.

        On a boxed AMS this is the second tag detection, which the unit needs to measure the spool.

        Usage
        -------
        `AFC_BAMBU_REID LANE=<lane>`

        Example
        -------
        ```
        AFC_BAMBU_REID LANE=lane1
        ```
        """
        lane_name = gcmd.get("LANE")
        lane, slot = self._gcmd_lane_slot("AFC_BAMBU_REID", gcmd, lane_name)
        self._bridge.send({"cmd": "reid", "unit": self.ams_index, "slot": slot})
        gcmd.respond_info(f"AFC_BAMBU_REID: sent re-identify to {self.name} bay {slot} "
                          f"({lane_name}). Watch for 'second detected' and a measurement.")

    cmd_AFC_BAMBU_CAPSCAN_help = ("Run the printer's capacity-measuring re-scan on a bay: the AMS "
                                  "re-reads the tag AND measures spool remain%. AFC_BAMBU_CAPSCAN "
                                  "LANE=<lane>")
    def cmd_AFC_BAMBU_CAPSCAN(self, gcmd: Any) -> None:
        """
        Read a spool's tag again and measure how much filament the spool holds, whatever
        measure_on_insert is set to. A scan the unit cannot run yet waits for its turn.

        Usage
        -------
        `AFC_BAMBU_CAPSCAN LANE=<lane>`

        Example
        -------
        ```
        AFC_BAMBU_CAPSCAN LANE=lane1
        ```
        """
        self._linked_bridge("AFC_BAMBU_CAPSCAN", gcmd)
        self._refuse_scan("AFC_BAMBU_CAPSCAN", gcmd)
        if self._is_lite():
            error_str = (f"AFC_BAMBU_CAPSCAN: {self.name} is an AMS Lite, which can't measure its "
                         f"spools")
            raise gcmd.error(error_str)
        if self._print_running():
            error_str = "AFC_BAMBU_CAPSCAN: not while a print is active"
            raise gcmd.error(error_str)
        lane, _slot = self._gcmd_lane_slot("AFC_BAMBU_CAPSCAN", gcmd, gcmd.get("LANE"))
        self._ask_scans("AFC_BAMBU_CAPSCAN", SCAN_MEASURE, [lane], gcmd)
        self._warn_bound_without_spoolman(lane)

    def _warn_bound_without_spoolman(self, lane: Any) -> None:
        """
        Say, when a measure is asked for, that it will not reach the Spoolman spool a lane is still
        bound to while the Spoolman module is off.

        :param lane: the lane being measured
        """
        sid = lane.spool_id
        if sid in (None, "", 0):
            return
        if self.afc.spoolman is None:
            return
        if self._spool is not None:
            return
        name = lane.name
        self.logger.warning(f"{self.name}: {name} is bound to Spoolman spool "
                            f"{sid}, and with RFID off (no rfid: True on its chain) "
                            f"this measurement stays on the lane and is not written "
                            f"to that spool. AFC reloads a bound lane's weight from "
                            f"Spoolman at restart, so {name} and spool {sid} can disagree.")

    def _supply_reading(self) -> Tuple[Optional[float], bool]:
        """
        This unit's own 24V jack as IT last reported it.

        :return tuple: (volts or None, whether it is recent enough to act on)
        """
        rec = self._chamber_record()
        if (rec is None
            or "ad_v" not in rec):
            return None, False
        return rec["ad_v"], self.reactor.monotonic() - rec["seen"] < EXT_SUPPLY_MAX_AGE

    def _heating_now(self) -> bool:
        """
        Whether this unit is putting power into its heater right now.

        :return bool: True while a cycle is running on this unit
        """
        if self._drying:
            return True
        rec = self._chamber_record()
        # A stopping unit emits another line or two, which must not read as a running cycle.
        return (rec is not None
                and self._record_fresh(rec)
                and rec["seen"] > self._dry_adopt_after)

    def _bus_supply_conflict(self) -> str:
        """
        Why this unit's heater must not start, in the operator's terms.

        :return str: the refusal, or "" to allow the start
        """
        if (not self.dry_bus_interlock
            or not self.has_heater
            or self._is_ht()):
            return ""
        for _n, u in self.printer.lookup_objects("AFC_BambuAMS"):
            # An unclaimed pool unit owns no chamber and would read another unit's telemetry.
            if (u is self
                or not u.has_heater
                or u.pool
                or u._is_ht()
                or u._bridge is not self._bridge
                or not u._heating_now()):
                continue
            volts, fresh = u._supply_reading()
            if (volts is not None
                and fresh
                and volts >= EXT_SUPPLY_MIN_V):
                continue
            if (volts is None
                or not fresh):
                # Drying without reporting its power: refuse, not guess.
                return (f"{u.name} is drying and has not reported its power "
                        f"source yet, so there is no way to tell whether it is "
                        f"running off the bus. Wait ~10s for it to report and "
                        f"start again, or add FORCE=1 if you know it is on its own 24V adapter.")
            return (f"{u.name} is already drying off the BUS ({volts:.1f}V at "
                    f"its 24V jack, so nothing is plugged into it). Two units "
                    f"heating off the bus wire collapse the supply and reset "
                    f"every AMS on it. Either stop {u.name}, or plug a 24V "
                    f"adapter into it -- once it reports ~24V this start goes "
                    f"through with it still running. FORCE=1 overrides.")
        return ""

    cmd_AFC_BAMBU_HEATER_START_help = ("Start AMS drying (AMS2 Pro / AMS HT). "
                                       "AFC_BAMBU_HEATER_START UNIT=<unit> [TEMP=55] [TIME=480] "
                                       "[ROTATE=0]")
    def cmd_AFC_BAMBU_HEATER_START(self, gcmd: Any) -> None:
        """
        Start drying on an AMS with a heater, such as the AMS 2 Pro or AMS HT.

        TIME is in minutes, up to 1440. FORCE=1 starts it even when the bus supply check reports a
        conflict.

        Usage
        -------
        `AFC_BAMBU_HEATER_START UNIT=<unit> [TEMP=<C>] [TIME=<min>] [ROTATE=<0|1>] [FORCE=<0|1>]`

        Example
        -------
        ```
        AFC_BAMBU_HEATER_START UNIT=Bambu_AMS_1 TEMP=55 TIME=480
        ```
        """
        bridge = self._linked_bridge("AFC_BAMBU_HEATER_START", gcmd)
        if not self.has_heater:
            gcmd.respond_info(f"AFC_BAMBU_HEATER_START: {self.name} has no drying heater "
                              f"(heater: false). Only an AMS 2 Pro or an AMS HT can dry.")
            return
        # Checked before the frame goes out.
        conflict = (self._bus_supply_conflict()
                    if gcmd.get_int("FORCE", 0) != 1 else "")
        if conflict:
            # Where the HT's refusals go, so the panel shows it as the reason.
            self._dry_host_refusal = conflict
            gcmd.respond_info(f"AFC_BAMBU_HEATER_START: {conflict}")
            return

        # Both refusals come before anything changes, so a refused start leaves the unit as it was.
        amsid = _gcmd_int(gcmd, "AMSID", self.dry_ams_id, 0, 0xFFFF)
        addr = _gcmd_int(gcmd, "ADDR", self.dry_dev_addr, 0, 0xFFFF)
        if ((amsid != self.dry_ams_id
             or addr != self.dry_dev_addr)
            and gcmd.get_int("FORCE", 0) != 1):
            error_str = (f"AFC_BAMBU_HEATER_START: AMSID/ADDR override ({amsid}/0x{addr:04X}) "
                         f"does not match {self.name}'s own addressing "
                         f"({self.dry_ams_id}/0x{self.dry_dev_addr:04X}), another "
                         f"unit's heater would be targeted. Drop the override, or add "
                         f"FORCE=1 for deliberate diagnostics.")
            raise gcmd.error(error_str)
        # Refused only when telemetry says the unit is absent.
        latest = bridge.latest_status()
        if (latest
            and not self._unit_online(latest)):
            error_str = (f"AFC_BAMBU_HEATER_START: {self.name} is not online -- nothing on "
                         f"the bus is answering for it, so the heater command would go "
                         f"nowhere. Check the unit is powered and chained, then retry.")
            raise gcmd.error(error_str)
        # Nothing else clears an HT's last refusal, which would then show over a dry that started.
        bridge.clear_dry_error(self.ams_index)
        # Clamped to dry_max_temp (65 AMS 2 Pro, 85 AMS HT).
        temp = gcmd.get_int("TEMP", 55, minval=0)
        if temp > self.dry_max_temp:
            gcmd.respond_info(f"AFC_BAMBU_HEATER_START: TEMP {temp}C exceeds {self.name}'s drying "
                              f"max {self.dry_max_temp}C -- clamping to {self.dry_max_temp}C.")
            temp = self.dry_max_temp
        tmin = gcmd.get_int("TIME", 480, minval=1, maxval=DRY_TIME_MAX)
        rot = gcmd.get_int("ROTATE", 0, minval=0, maxval=1)
        # The unit will not turn a spool with filament in its feeder, so the flag is dropped.
        if rot:
            committed = self._committed_lanes()
            if committed:
                rot = 0
                names = ", ".join(ln.name for ln in committed)
                gcmd.respond_info(f"AFC_BAMBU_HEATER_START: ROTATE disabled for {self.name} -- "
                                  f"{names} still has filament in the feeder, and the unit "
                                  f"will not turn a spool that does. Unload the bays and "
                                  f"leave the spools free to spin to dry with rotation. "
                                  f"Drying without it.")
        # Follower quiet unless a lane on this unit is in a toolhead.
        self._dry_host_refusal = ""
        self._drying = True
        # Telemetry from before now belongs to the old cycle.
        self._dry_adopt_after = self.reactor.monotonic()
        self._dry_seen_live = False
        if (self._following_lane is not None
            and self._tool_loaded_lane() is None):
            self.set_feed_assist(self._following_lane, False)
            self._following_lane = None
        bridge.send({"cmd": "dry", "unit": self.ams_index, "on": 1, "temp": temp, "time": tmin,
                     "rotate": rot, "addr": addr, "amsid": amsid})
        # The AMS does not report the duration, so time remaining exists only here.
        self._dry_started_at = self.reactor.monotonic()
        self._dry_minutes = int(tmin)
        self._dry_rotate = 1 if rot else 0
        # A boxed dry deafens the bridge's receiver while heating, so the target may never arrive.
        self._dry_temp = int(temp)
        gcmd.respond_info(f"AFC_BAMBU_HEATER_START: {self.name} drying at {temp}C for {tmin}min"
                          f"{' with spool rotation' if rot else ''}"
                          f" (addr 0x{addr:04X}, id {amsid}).")

    cmd_AFC_BAMBU_HEATER_STOP_help = "Stop AMS drying. AFC_BAMBU_HEATER_STOP UNIT=<unit>"
    def cmd_AFC_BAMBU_HEATER_STOP(self, gcmd: Any) -> None:
        """
        Stop drying on an AMS with a heater.

        Usage
        -------
        `AFC_BAMBU_HEATER_STOP UNIT=<unit>`

        Example
        -------
        ```
        AFC_BAMBU_HEATER_STOP UNIT=Bambu_AMS_1
        ```
        """
        if not self.has_heater:
            gcmd.respond_info(f"AFC_BAMBU_HEATER_STOP: {self.name} has no drying heater "
                              f"(heater: false) -- nothing to stop.")
            return
        bridge = self._bridge
        if (bridge is None
            or not bridge.is_connected()):
            error_str = (f"AFC_BAMBU_HEATER_STOP: BridgeBox not connected for {self.name}, so it "
                         f"was NOT told to stop and may still be heating. Run this again once it "
                         f"is connected, or switch the AMS off.")
            raise gcmd.error(error_str)
        # Same addr/amsid as the start, or an HT never hears the stop.
        bridge.send({"cmd": "dry", "unit": self.ams_index, "on": 0, "addr": self.dry_dev_addr,
                     "amsid": self.dry_ams_id})
        self._dry_host_refusal = ""
        self._forget_dry()
        gcmd.respond_info(f"AFC_BAMBU_HEATER_STOP: {self.name} drying stopped.")

    def _reset_dry_state(self) -> None:
        """
        Start with no drying cycle known, as for a unit that was just put on this bay.
        """
        # The firmware holds the follower off while drying, so the keep-alive tick stops too.
        self._drying: bool = False
        # What the host asked for; the AMS does not report it.
        self._dry_started_at: Optional[float] = None
        self._dry_minutes: int = 0
        self._dry_rotate: int = 0
        self._dry_temp: Optional[int] = None
        # Chamber telemetry must be newer than this to speak for the current cycle.
        self._dry_adopt_after: float = 0.0
        # A freshly started dry has not reported yet and must not be released as finished.
        self._dry_seen_live: bool = False
        # The unit's own countdown: its last reading, the reading its present run began with and the
        # end that one announced, and when it last ran down with the clock.
        self._dryrem_last: Optional[int] = None
        self._dryrem_run: Tuple[int, float] = (0, 0.0)
        self._dryrem_ticked_at: float = 0.0
        # Why the host refused the last start, and whether the unit's own refusal was logged.
        self._dry_host_refusal: str = ""
        self._dry_refusal_logged: bool = False

    def _forget_dry(self) -> None:
        """
        Drop a drying cycle that is over, so its wind-down is not taken for a running one.
        """
        self._drying = False
        self._dry_started_at = None
        self._dry_minutes = 0
        self._dry_rotate = 0
        self._dry_adopt_after = self.reactor.monotonic() + DRY_STOP_GRACE
        self._dry_seen_live = False

    cmd_AFC_BAMBU_SNIFF_help = ("Put this unit's BridgeBox into passive listen-only mode, or back. "
                                "AFC_BAMBU_SNIFF UNIT=<unit> ON=<0 or 1>")
    def cmd_AFC_BAMBU_SNIFF(self, gcmd: Any) -> None:
        """
        Put this unit's bridge into passive listen-only mode, or take it back out.

        Usage
        -------
        `AFC_BAMBU_SNIFF UNIT=<unit> [ON=<1 or 0>]`

        Example
        -------
        ```
        AFC_BAMBU_SNIFF UNIT=Bambu_AMS_1 ON=1
        ```
        """
        bridge = self._linked_bridge("AFC_BAMBU_SNIFF", gcmd, board=True)
        on = gcmd.get_int("ON", 1, minval=0, maxval=1)
        if on:
            # A bridge that silently stops driving mid-print costs the print.
            if self.afc.function.in_print():
                error_str = (f"AFC_BAMBU_SNIFF: refusing to sniff on {self.name} while "
                             f"a print is running -- sniff mode transmits nothing, so "
                             f"every load and unload on this BridgeBox would go nowhere.")
                raise gcmd.error(error_str)
        bridge.send({"cmd": "sniff", "on": on})
        if on:
            gcmd.respond_info(f"AFC_BAMBU_SNIFF: {self.name}'s BridgeBox only listens now. It "
                              f"will NOT drive its AMS units until ON=0 (or a reboot). "
                              f"Captured frames go to AFC.log as SNIFF lines.")
        else:
            gcmd.respond_info(f"AFC_BAMBU_SNIFF: {self.name}'s BridgeBox drives its units again.")

    cmd_AFC_BAMBU_UIDS_help = ("List the AMS UIDs on the bus, with what each unit holds, and the "
                               "BridgeBox's chip and firmware. AFC_BAMBU_UIDS [CHAIN=<chain>]")
    def cmd_AFC_BAMBU_UIDS(self, gcmd: Any) -> None:
        """
        List the AMS UIDs on the bus, read straight off the wire, with the BridgeBox's chip and
        firmware.

        Usage
        -------
        `AFC_BAMBU_UIDS [CHAIN=<chain>]`

        Example
        -------
        ```
        AFC_BAMBU_UIDS CHAIN=chain1
        ```
        """
        chain = gcmd.get("CHAIN", None)
        unit = self
        if chain is not None:
            master = self.printer.lookup_object(f"AFC_BridgeBox {chain}", None)
            unit = next((u for _, u in self.printer.lookup_objects("AFC_BambuAMS")
                         if (master is not None
                             and u.serial_port == master.serial_port)), None)
            if unit is None:
                error_str = f"AFC_BAMBU_UIDS: no BridgeBox chain named {chain}"
                raise gcmd.error(error_str)
        bridge = unit._linked_bridge("AFC_BAMBU_UIDS", gcmd, board=True)
        bridge.send({"cmd": "chain"})
        reactor = self.afc.reactor
        reactor.register_callback(lambda et: self._report_uids(bridge), reactor.monotonic() + 0.5)

    #: What became of the chain's last request to measure a spool, by the bridge's number for it.
    CAP_WHY = {0: "none since the BridgeBox started", 1: "opened",
               2: "refused, another one was open",
               3: "refused, the bay had one within 45s",
               4: "refused, measuring is off for the unit",
               5: "waits for the open one to close"}

    def _report_uids(self, bridge: Any) -> None:
        """
        Emit a chain's UIDs and per-index occupancy to the console, and the bridge's counters to
        AFC.log.

        :param bridge: the chain's bridge
        """
        htmask, fw, (locked, sent, acked) = bridge.chain_diag()
        chip = bridge.chip()
        board = f"BridgeBox chip {chip}, firmware {fw}" if chip else f"BridgeBox firmware {fw}"
        uids = bridge.chain_uids()
        if not uids:
            self.gcode.respond_info(f"AFC_BAMBU_UIDS: no AMS UIDs read yet ({board}) -- run it "
                                    f"again in a moment.")
            return
        slots = (bridge.latest_status() or {}).get("slots") or []
        tags = dict(enumerate(bridge._chain_tags.split(",")))
        lines = [f"Bambu AMS bus ({board}), the UID of each unit:"]
        for i, uid in enumerate(uids):
            held = [f"slot{s['i']}={s.get('material') or 'present'}" for s in slots
                    if (s["unit"] == i
                        and s.get("present"))]
            flag = "  [HT-flagged]" if htmask & (1 << i) else ""
            # Announce-reply tag byte, for observation only: one unit can report different values.
            tag = f"  tag={tags[i]}" if tags.get(i) else ""
            lines.append(f"  chain index {i}: {uid or '(none)'}{flag}{tag}  <- "
                         f"{', '.join(held) or '(empty)'}")
        lines.append("Configured units:")
        measuring = bridge._chain_capmask or 0
        for _, unit in self.printer.lookup_objects("AFC_BambuAMS"):
            # A pool unit without an AMS has no place in the chain.
            if (unit._bridge is not bridge
                or unit.pool):
                continue
            bit = 1 << unit.ams_index
            mark = ""
            if unit._is_ht():
                # An HT without its flag gets no insert scan.
                mark = ("  [HT, flag OK]" if htmask & bit
                        else "  [HT, FLAG MISSING -- insert-scan will NOT fire]")
            on = bool(measuring & bit)
            line = (f"  {unit.name} -> chain index {unit.ams_index}{mark}  "
                    f"measure={'on' if on else 'off'}")
            # They differ only if a push was lost, which nothing else shows.
            cycle = unit._scan_cycle
            if (on != unit.measure_on_insert
                and (cycle is None
                     or not cycle.switched_on)):
                line += (f"  [MISMATCH -- config says {'on' if unit.measure_on_insert else 'off'}; "
                         f"re-push with a Klipper restart]")
            # An AMS HT whose address the bridge was not given is never asked what it has to say.
            address = bridge.mcaddr_ack(unit.ams_index)
            line += "  address=" + ("not set" if address is None else f"0x{address:04X}")
            lines.append(line)
        self.gcode.respond_info("\n".join(lines))
        why = bridge._chain_capwhy
        bay = f"unit {bridge._chain_capwhy_unit} slot {bridge._chain_capwhy_slot} " if why else ""
        self.logger.debug(f"{self.name}: AFC_BAMBU_UIDS: last measuring window: {bay}"
                          f"{self.CAP_WHY.get(why, 'unknown')}, {bridge._chain_capn} capacity "
                          f"frames, diag 0x{bridge._chain_capdiag:04X}; HT select sent={sent} "
                          f"acked={acked} id={locked}")

    def _recover_to_bay(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Stop the AMS, reel this lane's filament back to the bay, and clear its loaded/error
        state. A unit that is latched in its error state is re-homed first, which leaves the
        other units on the bus.

        :param lane: The lane to recover
        :param gcmd: command context the reel-back and LED macros run through
        """
        # So the re-arm timer doesn't fight the reel-back.
        self.set_feed_assist(lane, False)
        try:
            # A TIMEOUT/error (state:7) blocks the reel-back.
            if self._clear_latched_error(lane, "the reel-back"):
                self.eject_lane(lane, gcmd)
        except Exception as e:
            self.logger.warning(f"{self.name}: recover reel-back for {lane.name} did not "
                                f"complete: {e}")
            self.logger.debug(f"{self.name}: the reel-back of {lane.name} failed",
                              traceback=traceback.format_exc())
        # A reeled-back spool stays in the bay, so a present bay is LOADED.
        extruder = lane.extruder_obj
        if (extruder is not None
            and extruder.lane_loaded == lane.name):
            # Or AFC takes the lane for loaded, and a change to it feeds nothing.
            lane.set_tool_unloaded(normal_toolchange=lane.name == self.afc.current, gcmd=gcmd)
        lane.tool_loaded = False
        slot = self._slot_of(lane)
        if (slot is not None
            and self._slots[slot].get("present")):
            lane.loaded_to_hub = True
            lane.status = AFCLaneState.LOADED
            self.lane_loaded(lane, gcmd=gcmd)
            self.lane_illuminate_spool(lane)
        else:
            lane.loaded_to_hub = False
            lane.status = AFCLaneState.NONE
            self.lane_not_ready(lane, gcmd)
        if self._is_virtual_hub(lane):
            lane._load_state = False
        self.afc.save_vars()

    def _handle_disconnect(self) -> None:
        """
        Tear down the shared bridge on host disconnect / FIRMWARE_RESTART.
        """
        bridge = _bridge_mod._BRIDGES.pop(self.serial_port, None)
        if bridge is not None:
            bridge.stop()
        self._bridge = None

    def _reset_connection_state(self) -> None:
        """
        Forget the presence history of the last bridge connection.
        """
        self._present_seen = set()
        self._removed_bays = set()
        self._defaults_due = {}
        self._defaults_quiet = set()
        self._meas_departed = {}
        # Nothing about the bays counts until this bridge has asked the unit.
        self._presence_ok = False
        self._presence_wait_said = False
        # A BMCU has its power from the bridge.
        self._bmcu_stage = {}
        self._bmcu_free = set()

    def _reset_lookup_state(self) -> None:
        """
        Forget what goes with _spoolman_latched and _scanned_bays: the lanes a removal edge cleared,
        the answers of the lookups the latch records, and the bays whose lookups are match-only
        (_note_dropped_link).
        """
        self._cleared_bays = set()
        self._lookup_retry = {}
        self._lookup_refused = {}
        self._match_only_bays = set()
        # Defaults on a lane nothing knew about still stand in for a read after a reconnect.
        self._defaulted_bays = set()
        self._restored_bays = set()

    def _prime_scan_baseline(self, _et: Optional[float] = None, *, gcmd: AFCGcmd) -> None:
        """
        Arm insert-edge scanning once the boot/claim baseline has settled.

        :param _et: reactor time of this firing (unused)
        :param gcmd: command context a lane's Spoolman bind runs through
        """
        # Before the first poll every bay reads empty, and a blank record would give the lane
        # defaults over the real tag.
        if (not self._presence_ok
            or self._rereads_owed()):
            if not self._prime_waiting:
                self._prime_waiting = True
                self.logger.debug(f"{self.name}: scan priming waits until the "
                                  f"BridgeBox has polled this unit and re-read its bays")
            return
        self._prime_waiting = False
        self._reread_wait_t0 = None
        self._scan_primed = True
        # A pool unit claimed live missed PREP's lane test.
        claimed_live = not self._prep_seen
        # Checked before the passes below read those lanes.
        if self._held_lanes:
            self._resolve_held_lanes(gcmd)
        if claimed_live:
            self._prep_claimed_lanes(gcmd)
            self._prep_seen = True
            self._print_claimed_prep()
            self.arriving = False
        self._reconcile_empty_bays()
        self._restore_untagged_defaults(claimed_live=claimed_live, gcmd=gcmd)
        # Once only: a reconnect must not bring back a lane the user has cleared.
        if self._held_lanes:
            self._held_lanes = {}

    # (saved key, lane attribute) pairs AFC_prep copies off VarFile.unit.
    _CLAIM_RESTORE_FIELDS = (
        ("material", "material"),
        ("color", "color"),
        ("multi_color_hexes", "multi_color"),
        ("color_mode", "color_mode"),
        ("filament_name", "filament_name"),
        ("spool_vendor", "spool_vendor"),
        ("weight", "weight"),
        ("density", "filament_density"),
        ("diameter", "filament_diameter"),
        ("empty_spool_weight", "empty_spool_weight"),
        ("bed_temp", "bed_temp"),
        ("extruder_temp", "extruder_temp"),
    )

    #: Of those, the ones AFC_prep reads as numbers ("" and NONE are none).
    _CLAIM_NUMERIC_FIELDS = ("weight", "bed_temp", "extruder_temp")

    def _restore_claimed_lane_vars(self, lane: Any, saved: Optional[Dict[str, Any]] = None, *,
                                   gcmd: AFCGcmd) -> bool:
        """
        Give a lane on a claimed pool unit the saved state PREP gives every AFC lane at boot.

        :param lane: The AFC lane object
        :param saved: the lane's record; None reads it (_persisted_lane)
        :param gcmd: command context the spool re-fetch runs through
        :return bool: True if the record carries a spool (a Spoolman link or a material)
        """
        if saved is None:
            saved = self._persisted_lane(lane.name)
        if not saved:
            return False
        spool_id = saved.get("spool_id")
        has_spool_id = spool_id not in (None, "", 0)
        # With no spool named, its temperatures and weight are the last spool's.
        names_spool = (has_spool_id
                       or saved.get("material") not in (None, ""))
        if names_spool:
            self._restore_spool_fields(lane, saved)
        linked = (has_spool_id
                  and self.afc.spoolman is not None)
        if ("need_purge" in saved
            and not linked):
            lane.need_purge = bool(saved["need_purge"])
        if "runout_lane" in saved:
            runout = saved["runout_lane"]
            lane.runout_lane = None if runout in (None, "", "NONE") else runout
        if isinstance(saved.get("td1_data"), dict):
            lane.td1_data = dict(saved["td1_data"])
        if has_spool_id:
            lane.spool_id = spool_id
        if linked:
            self.afc.spool.set_spoolID(
                lane, spool_id, save_vars=False,
                on_done=lambda: self._link_landed(lane, spool_id, "callback"), gcmd=gcmd)
        return names_spool

    @staticmethod
    def _restore_spool_fields(lane: Any, saved: Dict[str, Any]) -> None:
        """
        Give a lane the spool values of its saved record.

        :param lane: The AFC lane object
        :param saved: the lane's record
        """
        sub = str(saved.get("sub_type") or "").strip()
        if (sub
            and not lane.sub_type):
            lane.sub_type = sub
        for key, attr in afcBambuAMS._CLAIM_RESTORE_FIELDS:
            val = saved.get(key)
            if val in (None, "", "NONE"):
                continue
            if (key in afcBambuAMS._CLAIM_NUMERIC_FIELDS
                and not isinstance(val, (int, float))):
                try:
                    val = float(val)
                except (TypeError, ValueError):
                    continue
            setattr(lane, attr, list(val) if isinstance(val, list) else val)

    def _apply_held_lanes(self, gcmd: AFCGcmd) -> None:
        """
        Put the records the master handed this claim onto its lanes, and give the lane AFC records
        in a toolhead what PREP gives it, as PREP does for every AFC lane at boot.

        :param gcmd: command context a lane re-synced to its extruder runs through
        """
        held = self._held_lanes
        self._dropped_links = {}
        # Lanes this claim's records save as loaded.
        self._toolhead_records = (
            None if held is None
            else {n for n, r in held.items() if (r or {}).get("tool_loaded")})
        for name, rec in (held or {}).items():
            lane = self.lanes.get(name)
            if (lane is None
                or not rec):
                continue
            try:
                self._restore_claimed_lane_vars(lane, rec, gcmd=gcmd)
            except Exception:
                self.logger.debug(f"{self.name}: could not restore {name}'s saved record",
                                  traceback=traceback.format_exc())
        self._restore_toolhead_lane(gcmd)

    def _toolhead_record_is_mine(self, lane_name: str) -> bool:
        """
        Whether AFC's record of ``lane_name`` in a toolhead is this unit's.

        :param lane_name: a lane of this unit
        :return bool: True when the record may be restored onto the lane
        """
        if (self._master is not None
            and self._master.loaded_lane_moved(lane_name)):
            return False
        return (self._toolhead_records is None
                or lane_name in self._toolhead_records)

    def _not_mine_text(self, ext_name: str, lane_name: str) -> str:
        """
        The warning for a lane AFC records in a toolhead whose record from this claim does not show
        it loaded (_toolhead_record_is_mine).

        :param ext_name: the extruder that records the lane
        :param lane_name: the lane, one of this unit's
        :return str: the warning
        """
        uid = self.unit_uid
        master = self._master
        rec = (self._held_lanes or {}).get(lane_name)
        other = master.bay_records_uid(self.name) if master is not None else None
        hint = master._unset_hint([lane_name]) if master is not None else "UNSET_LANE_LOADED"
        if (rec
            or (other
                and str(other).strip().upper() != str(uid or "").strip().upper())):
            why = (f"{lane_name} was not saved loaded under this unit "
                   f"({uid}), so the filament in {ext_name} is not from this unit and")
        else:
            why = (f"no saved record of {lane_name} is attributed to this "
                   f"unit ({uid}), so AFC cannot tell which unit the "
                   f"filament in {ext_name} is from, and")
        return (f"{self.name}: {ext_name} records {lane_name} as "
                f"loaded, but {why} {lane_name} is left unloaded. Unload "
                f"that filament by hand and run {hint} to clear the record.")

    def _restore_toolhead_lane(self, gcmd: AFCGcmd) -> None:
        """
        Give a claimed lane that AFC records in a toolhead what PREP gives that lane at boot, moving
        no filament.

        :param gcmd: command context the re-sync to the extruder runs through
        """
        current = self.afc.function.get_current_lane()
        for ext_name, ext in self.afc.tools.items():
            lane = self.lanes.get(ext.lane_loaded)
            if lane is None:
                continue
            if not self._toolhead_record_is_mine(lane.name):
                if not self._lane_was_moved(lane.name):
                    self.logger.warning(self._not_mine_text(ext_name, lane.name))
                continue
            lane.tool_loaded = True
            if lane.name == current:
                lane.sync_to_extruder(gcmd=gcmd)
            self._prep_tooled_lane(lane, current, gcmd)
            self.afc.spool.set_snapmaker_filament_params(lane)

    def _lane_was_moved(self, name: str) -> bool:
        """
        Whether AFC's loaded-lane record for a lane belongs to the unit that held the lane before.

        :param name: the lane's name
        :return bool: True while the record is the other unit's
        """
        return (self._master is not None
                and self._master.loaded_lane_moved(name))

    def _prep_tooled_lane(self, lane: Any, current: Optional[str], gcmd: AFCGcmd) -> None:
        """
        Give a lane AFC records in its toolhead what PREP gives it: Tooled, with the tool loaded
        LED and Spoolman's active spool when it is AFC's current lane and the idle LED on a
        docked tool.

        :param lane: a lane its extruder records as loaded
        :param current: AFC's current lane
        :param gcmd: command context the LED macros run through
        """
        if lane.name == current:
            self.afc.spool.set_active_spool(lane.spool_id)
            self.lane_tool_loaded(lane, gcmd=gcmd)
        else:
            self.lane_tool_loaded_idle(lane, gcmd=gcmd)
        lane.status = AFCLaneState.TOOLED

    def _lane_on_defaults(self, lane: Any) -> bool:
        """
        Whether a lane carries only AFC's defaults: no Spoolman link and no variant, AFC's default
        material, its default color or none, and what apply_filament_defaults leaves besides: no
        extruder temperature, the 1000 g it seeds or no weight, and the bed temperature it derives
        from the material or none.

        :param lane: the lane
        :return bool: True when nothing on the lane is more than the defaults
        """
        afc = self.afc
        dmat = str(afc.default_material_type or "").strip()
        if (not dmat
            or lane.spool_id not in (None, "", 0)
            or str(lane.sub_type or "").strip()):
            return False
        material = str(lane.material or "").strip()
        if material.lower() != dmat.lower():
            return False
        if _color_key(lane.color) not in ("", _color_key(getattr(afc, "default_color", ""))):
            return False
        if lane.extruder_temp not in (None, ""):
            return False
        try:
            weight = float(lane.weight or 0)
            bed = lane.bed_temp
            bed = None if bed in (None, "") else float(bed)
        except (TypeError, ValueError):
            return False
        if (weight
            and abs(weight - 1000.0) > 0.05):
            return False
        derived = {bed_temp_for_material(material), default_bed_temp_for_material(material)}
        return (bed is None
                or any((d is not None
                        and abs(bed - float(d)) < 0.05)
                       for d in derived))

    @staticmethod
    def _other_spool(lane: Any, info: dict) -> bool:
        """
        Whether a bay's tag shows that its spool is not the one the lane's restored record
        describes, for a record with no Spoolman link.

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record
        :return bool: True when the tag is another spool's
        """
        tag = info.get("material")
        if (not tag
            or str(tag).lower() == "unknown"):
            return False
        material, sub = _split_bambu_material(tag)
        lane_sub = str(lane.sub_type or "").strip().lower()
        if (lane_sub
            and sub
            and sub.strip().lower() != lane_sub):
            return True
        lc = _color_key(lane.color)
        rc = _color_key(info.get("color"))
        if (lc
            and rc
            and lc != rc):
            return True
        if (lc
            and not rc
            and info.get("color_black")
            and lc != "000000"):
            return True
        if (not lc
            and rc
            and lane_sub
            and not info.get("color_black")):
            return True
        if not _materials_differ(lane.material, material):
            return False
        return not _lane_color_is_records(lane, info)

    def _held_verdict(self, lane: Any, info: dict) -> str:
        """
        What a bay's tag says of the record its lane kept from the claim.

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record, tagged
        :return str: "keep", "other" (another spool's tag) or "defaults"
        """
        if lane.spool_id not in (None, "", 0):
            return "keep"
        if self._lane_on_defaults(lane):
            return "defaults"
        return "other" if afcBambuAMS._other_spool(lane, info) else "keep"

    def _take_tag_identity(self, lane: Any, info: dict) -> bool:
        """
        Give a lane that keeps its restored record the material and color of the tag of the same
        spool.

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record, tagged
        :return bool: True if the lane changed
        """
        changed = False
        material, _sub = _split_bambu_material(info.get("material") or "")
        if (material
            and lane.material != material):
            had = bool(lane.material)
            density = lane.filament_density
            lane.material = material
            if (had
                and density is not None):
                lane.filament_density = density
            changed = True
        color = info.get("color")
        if (color
            and _color_key(lane.color) != color):
            lane.color = f"#{color}"
            changed = True
        if changed:
            lane.send_lane_data()
        return changed

    def _keep_held_record(self, lane: Any, info: dict) -> None:
        """
        Keep a record the bay's tag shows is its spool's: the tag's material and color go on the
        lane (_take_tag_identity), and the bay is held like any lane AFC restored (_afc_owned).

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record, tagged
        """
        slot = info.get("index")
        if self._take_tag_identity(lane, info):
            self.afc.save_vars()
        self._afc_owned.add(slot)
        self._check_kept_link(lane, info)

    def _drop_held_record(self, lane: Any, info: dict, defaults: bool = False,
                          why: Optional[str] = None) -> None:
        """
        Clear a lane whose restored record the bay's tag shows is another spool's, so the tag is
        applied as a read: profile, temperatures, TD-1 data, need_purge and the Spoolman link go
        with the record.

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record, tagged
        :param defaults: the record is only AFC's defaults
        :param why: how the tag was found to be another spool's, for the line; None when its
        material, variant or color says so
        """
        slot = info.get("index")
        bay = f"bay {slot + 1}" if isinstance(slot, int) else "its bay"
        sid = lane.spool_id
        if defaults:
            routine_info(self.logger, f"{self.name}: {lane.name} -- the tag in {bay} "
                                      f"replaces the AFC defaults saved for this lane")
        else:
            was = " ".join(str(v) for v in (lane.material, lane.color) if v)
            routine_info(self.logger,
                         f"{self.name}: {lane.name} -- the tag in {bay} "
                         f"({info.get('material')}"
                         + (f" #{_color_key(info.get('color'))}"
                            if info.get("color") else "")
                         + ") is not the spool saved for this lane"
                         + (f" ({why})" if why else f" ({was})" if was else "")
                         + "; the tag replaces the saved record"
                         + (f" and its link to spool {sid}"
                            if sid not in (None, "", 0) else ""))
        self._clear_lane_filament(lane)
        self._unbind_spool(lane, "the tag in the bay is another spool's")
        afcBambuAMS._forget_lane_extras(lane)
        self._note_dropped_link(lane, sid)
        self._afc_owned.discard(slot)

    @staticmethod
    def _forget_lane_extras(lane: Any) -> None:
        """
        Clear what a restored record gave a lane besides its profile and link: temperatures, TD-1
        data and need_purge are the departed spool's.

        :param lane: the lane
        """
        for attr, blank in (("extruder_temp", None), ("bed_temp", None), ("td1_data", {}),
                            ("need_purge", False)):
            setattr(lane, attr, blank)

    def _note_dropped_link(self, lane: Any, spool_id: Any, tagged: bool = True) -> None:
        """
        Remember a Spoolman link a record lost on this claim, so its fetch landing afterwards is
        undone (_link_landed).

        :param lane: the lane
        :param spool_id: the link it lost; nothing when it had none
        :param tagged: the record was dropped for the tag in its bay; False for a bay found empty
        (_reconcile_empty_bays)
        """
        if spool_id in (None, "", 0):
            return
        self._dropped_links[lane.name] = str(spool_id)
        slot = self._slot_map.get(lane.name)
        if (tagged
            and slot is not None):
            self._match_only_bays.add(slot)

    def _link_landed(self, lane: Any, spool_id: Any, gcmd: AFCGcmd) -> None:
        """
        The claim's Spoolman fetch for a lane's saved link has landed.

        :param lane: the lane the fetch was for
        :param spool_id: the link it fetched
        :param gcmd: command context the bay's Spoolman bind runs through
        """
        name = lane.name
        if (self._dropped_links.get(name) != str(spool_id)
            or str(lane.spool_id) != str(spool_id)):
            return
        del self._dropped_links[name]
        self.logger.debug(f"{self.name}: spool {spool_id}'s Spoolman data landed "
                          f"on {name} after its saved record was dropped -- clearing it again")
        self._clear_lane_filament(lane)
        self._unbind_spool(lane, "its saved record was dropped")
        afcBambuAMS._forget_lane_extras(lane)
        slot = self._slot_map.get(name)
        info = self._slots[slot] if slot is not None else {}
        if (info.get("present")
            and info.get("material")):
            self._spoolman_latched.discard(slot)
            self._surface_slot_info(lane, info, gcmd)
        lane.send_lane_data()
        self.afc.save_vars()

    def _check_kept_link(self, lane: Any, info: dict,
                         answered: Optional[Callable[..., None]] = None) -> bool:
        """
        Ask Spoolman, off the reactor, whether the spool a kept record links is the reel in its bay
        (_kept_link_proof).

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record, tagged
        :param answered: called on the reactor with every answer, in place of
        _kept_link_contradicted: what shows another reel, or None, and the gcmd to go on with
        :return bool: True when Spoolman is being asked
        """
        sid = lane.spool_id
        uid = info.get("rfid_uid")
        tray = afcBambuAMS._norm_tray(info.get("tray_uid") or "")
        slot = info.get("index")
        afc = self.afc
        if (sid in (None, "", 0)
            or not uid
            or slot is None
            or afc.spoolman is None):
            return False
        spoolman = self._spool
        if spoolman is None:
            return False
        reactor = self.afc.reactor

        def job(log: Any) -> None:
            """
            Worker-thread half: Spoolman's answer, no Klipper state.

            :param log: takes what is said here
            """
            try:
                why = self._kept_link_proof(sid, uid, tray, spoolman._binding_contradicted)
            except Exception as e:
                # Spoolman did not answer, which shows nothing.
                log.debug(f"{self.name}: could not check spool #{sid} in Spoolman: {e}",
                          traceback=traceback.format_exc())
                why = None
            if answered is not None:
                reactor.register_async_callback(lambda _et: answered(why, "callback"))
            elif why:
                reactor.register_async_callback(
                    lambda _et: self._kept_link_contradicted(slot, sid, uid, why, gcmd="callback"))

        spoolman._spoolman_bg(job)
        return True

    @staticmethod
    def _norm_tray(tray_uid: Any) -> str:
        """
        Normalize a tag's tray UID as Spoolman's tray_uid is.

        :param tray_uid: a tag's tray UID as the bay's record carries it
        :return str: lowercase hex, "" for none or an unread all-zero one
        """
        import afc_lib.bambu.spoolman as rfid
        return rfid._norm_tray_uid(tray_uid) if tray_uid else ""

    def _linked_spool(self, spool_id: Any) -> Tuple[Any, Any, Optional[dict]]:
        """
        Spoolman's record of a spool.

        :param spool_id: the Spoolman spool id
        :return tuple: (the Bambu Spoolman module, the Spoolman client, the spool); the client
        and spool are None when Spoolman cannot be asked or does not answer
        """
        import afc_lib.bambu.spoolman as rfid
        client = rfid._bambu_spoolman_client(self.afc)
        spool = client.get_spool(int(spool_id)) if client is not None else None
        return rfid, client, (spool if isinstance(spool, dict) else None)

    def _kept_link_proof(self, spool_id: Any, uid: str, tray: str,
                         check: Callable[[Any, str], bool]) -> Optional[str]:
        """
        What Spoolman records that shows the reel in a bay is not the spool a kept record links.

        :param spool_id: the link the record kept
        :param uid: the chip UID of the tag in the bay
        :param tray: the tag's tray UID, normalized; "" for none
        :param check: BambuSpoolman._binding_contradicted
        :return str: what Spoolman records, for the line; None when nothing shows another spool
        """
        if (not tray
            and check(spool_id, uid)):
            return f"Spoolman records other tags for spool {spool_id}"
        rfid, client, spool = self._linked_spool(spool_id)
        if spool is None:
            return None
        held = rfid._spool_tray_uid(spool) if tray else ""
        if held:
            return (None if held == tray else
                    f"Spoolman records another reel for spool {spool_id}")
        if rfid._norm_uid(uid) in rfid._spool_uids(spool):
            return None
        found, by_tray, _dupe = rfid.match_spool_for_tag(client, uid, tray)
        fid = (found or {}).get("id")
        if (fid in (None, "")
            or str(fid) == str(spool_id)):
            return None
        return f"Spoolman records this {'reel' if by_tray else 'tag'} on spool {fid}"

    def _kept_link_contradicted(self, slot: int, spool_id: Any, uid: str,
                                why: Optional[str] = None, *, gcmd: AFCGcmd) -> None:
        """
        Spoolman says the spool a kept record links is not the reel in its bay (_check_kept_link):
        the tag replaces the record and its link and is applied as a read, as for any other spool's
        tag.

        :param slot: 0-based AMS slot index
        :param spool_id: the link that was checked
        :param uid: the tag UID that was checked
        :param why: what Spoolman records, for the line
        :param gcmd: command context the bay's Spoolman bind runs through
        """
        lane = self._lane_for_slot(slot)
        info = self._slots[slot]
        if (lane is None
            or not info.get("present")
            or info.get("rfid_uid") != uid
            or str(lane.spool_id) != str(spool_id)):
            return
        self._restored_bays.discard(slot)
        self._drop_held_record(lane, info,
                               why=why or f"Spoolman records other tags for spool {spool_id}")
        self._spoolman_latched.discard(slot)
        self._surface_slot_info(lane, info, gcmd)
        self.afc.save_vars()

    def _resolve_held_lanes(self, gcmd: AFCGcmd) -> None:
        """
        At scan priming, settle the records a claim put on its lanes against what each bay holds.

        :param gcmd: command context a bay's Spoolman bind runs through
        """
        held = self._held_lanes or {}
        slots = self._slots
        kept: List[str] = []
        stock: List[str] = []
        order = sorted(self._slot_map.items(), key=lambda kv: kv[1])
        for name, slot in order:
            rec = held.get(name) or {}
            lane = self.lanes.get(name)
            if (lane is None
                or not (0 <= slot < len(slots))
                or (rec.get("spool_id") in (None, "", 0)
                    and rec.get("material") in (None, ""))):
                continue
            info = slots[slot] or {}
            if not info.get("present"):
                continue
            if (lane.spool_id in (None, "", 0)
                and lane.material in (None, "")):
                continue
            tag = info.get("material")
            if (tag
                and str(tag).lower() != "unknown"
                and not info.get("reread_pending")):
                verdict = self._held_verdict(lane, info)
                if verdict != "keep":
                    self._drop_held_record(lane, info, defaults=verdict == "defaults")
                    self._surface_slot_info(lane, info, gcmd)
                    continue
                self._keep_held_record(lane, info)
                self.logger.debug(f"{self.name}: {lane.name} keeps its saved "
                                  f"record: the tag in bay {slot + 1} ({tag}) is the same spool")
                continue
            if self._lane_on_defaults(lane):
                self._defaulted_bays.add(slot)
                stock.append(lane.name)
                continue
            self._restored_bays.add(slot)
            sid = lane.spool_id
            kept.append(lane.name + (f" (spool {sid})"
                                     if sid not in (None, "", 0) else ""))
        parts = []
        if kept:
            one = len(kept) == 1
            parts.append(f"restored the saved record{'' if one else 's'} of the "
                         f"untagged spool{'' if one else 's'} on {', '.join(kept)}")
        if stock:
            one = len(stock) == 1
            parts.append(
                f"{', '.join(stock)} {'has' if one else 'have'} only the AFC "
                f"defaults saved last session, as nothing has read "
                f"{'its spool' if one else 'their spools'}; reseat "
                f"{'it' if one else 'them'}, or run AFC_BAMBU_SCAN LANE="
                + (stock[0] if one else "<lane>"))
        if parts:
            routine_info(self.logger, f"{self.name}: " + "; ".join(parts))

    def _settle_restored_bay(self, lane: Any, info: dict) -> None:
        """
        Settle the first tag a bay reports against the record its lane kept at scan priming with no
        tag read (see _resolve_held_lanes).

        :param lane: the lane mapped to the bay
        :param info: the bay's normalized record, occupied
        """
        slot = info.get("index")
        tag = info.get("material")
        if (slot not in self._restored_bays
            or not tag
            or str(tag).lower() == "unknown"):
            return
        self._restored_bays.discard(slot)
        if self._held_verdict(lane, info) != "keep":
            self._drop_held_record(lane, info)
            return
        self._keep_held_record(lane, info)

    def _prep_claimed_lanes(self, gcmd: AFCGcmd) -> None:
        """
        The claim-time equivalent of the PREP lane-test's data half.

        :param gcmd: command context a bay's Spoolman bind runs through
        """
        slots = self._slots
        waiting = self._restored_bays | self._defaulted_bays
        for name, slot in self._slot_map.items():
            lane = self.lanes.get(name)
            if (lane is None
                or not (0 <= slot < len(slots))):
                continue
            info = slots[slot]
            if (not info
                or not info.get("present")
                or slot in waiting):
                continue
            if (lane.material
                or lane.spool_id):
                self._afc_owned.add(slot)
            elif (info.get("material")
                  or info.get("rfid_uid")):
                self._surface_slot_info(lane, info, gcmd)
            # A present bay with no tag goes to _restore_untagged_defaults, run on every claim.

    def _print_claimed_prep(self) -> None:
        """
        Print the PREP block a live-claimed unit missed at boot.
        """
        self.logger.info(f"{self.type} {self.name} Prepping lanes")
        slots = self._slots
        latest = self._bridge.latest_status() if self._bridge else None
        online = self._unit_online(latest)
        ok = self._bridge is not None
        order = sorted(self._slot_map.items(), key=lambda kv: kv[1])
        for name, slot in order:
            lane = self.lanes.get(name)
            if lane is None:
                continue
            info = slots[slot] if 0 <= slot < len(slots) else {}
            _p, _s, _l, msg = prep_lane_state(info or {},
                                              lane.tool_loaded, online,
                                              fallback_material=lane.material)
            self.logger.info(f"{lane.name} tool cmd: {lane.map_to_string()} {msg}")
        self.logger.raw(self.logo if ok else self.logo_error)

    def _handle_ready(self) -> None:
        """
        Build the slot map and connect to the bridge once the reactor is up.
        """
        if self.lanes:
            try:
                self._slot_map = build_slot_map(self.lanes, self.SLOTS_PER_UNIT)
            except ValueError as e:
                error_str = f"AFC_BambuAMS {self.name}: {e}"
                raise error(error_str)
        # Pinless lanes default _load_state=True and would read loaded until the first frame.
        for lane in self.lanes.values():
            if self._is_virtual_hub(lane):
                lane._load_state = False
        if not self.serial_port:
            self.logger.info(f"{self.name}: no serial_port configured -- unit "
                             f"stays offline. (A section with no serial_port is usually a "
                             f"leftover in AFC_auto_vars.cfg for a renamed or removed "
                             f"unit; it is safe to delete that section.)")
            return
        # One bridge per serial port, shared by the chained units.
        bridge = _bridge_mod._BRIDGES.get(self.serial_port)
        fresh = bridge is None
        if fresh:
            bridge = BambuBridge(self._open_serial, self.afc.reactor, self.logger)
            if self._tcp_key_store:
                bridge.store_key = self.tcp_key
            _bridge_mod.attach_wifi(self.serial_port, bridge)
            _bridge_mod.attach_led(self.serial_port, bridge)
            # One narration file per master: boxed units on different buses all narrate as 0x0700.
            log_file = self.printer.start_args.get("log_file")
            if log_file:
                bridge.set_narration_log(os.path.dirname(log_file),
                                         _bridge_log_tag(self.serial_port))
            _bridge_mod._BRIDGES[self.serial_port] = bridge
        self._bridge = bridge
        bridge.add_listener(self._on_status)
        bridge.add_reconnect_listener(self._on_bridge_reconnect)
        if self.pool:
            # Idle pool unit: no announce, index or timers until claim() runs.
            if fresh:
                bridge.start(may_be_late=self._bridge_may_be_late())
                if self.variant != "auto":
                    bridge.send({"cmd": "variant", "set": self.variant})
                bridge.send({"cmd": "status"})
                self.logger.debug(f"{self.name}: brought the BridgeBox up as the "
                                  f"pool owner on {self.serial_port} (variant="
                                  f"{self.variant}); units claim onto it live.")
            return
        # A tool-loaded lane needs the mode-07 signal, or a blind feed at idle stall-retracts.
        self.afc.reactor.register_callback(lambda et: self._startup_restore_loaded("callback"),
                                           self.afc.reactor.monotonic() + 5.0)
        # So only real inserts scan, and present bays with no tag get defaults.
        self.afc.reactor.register_callback(lambda et: self._prime_scan_baseline(gcmd="callback"),
                                           self.afc.reactor.monotonic() + 8.0)
        # Re-selects only on real extrusion.
        if self._follow_timer is None:
            self._follow_timer = self.afc.reactor.register_timer(
                self._follow_tick, self.afc.reactor.monotonic() + self.follow_poll_interval)
        # A power-cycled unit can re-enroll elsewhere.
        if (self.unit_uid
            and self._uid_watch_timer is None):
            self._uid_watch_timer = self.afc.reactor.register_timer(
                self._uid_watch_tick, self.afc.reactor.monotonic() + 30.0)
        # Chain indices shuffle across power cycles and everything per-unit is keyed by ams_index.
        if not fresh:
            if self.unit_uid:
                self._resolve_uid_blocking()
            self._announce_unit()
            self.logger.debug(f"{self.name}: sharing the BridgeBox on {self.serial_port} "
                              f"(ams_index={self.ams_index})")
            return
        bridge.start(may_be_late=self._bridge_may_be_late())
        # 'auto' lets the firmware probe both bus addresses.
        if self.variant != "auto":
            bridge.send({"cmd": "variant", "set": self.variant})
        if self.unit_uid:
            self._resolve_uid_blocking()
        self._announce_unit()
        # So the lanes show real presence before the first periodic poll.
        bridge.send({"cmd": "status"})
        self.logger.debug(f"{self.name}: BridgeBox connected on {self.serial_port} "
                          f"(variant={self.variant}, ams_index={self.ams_index})")
        # Bambu's bus limits: up to 4 four-slot AMS, 8 HT, 12 total.
        warn = check_ams_limits([unit.ams_model for _, unit
                                 in self.printer.lookup_objects("AFC_BambuAMS")])
        if warn:
            self.logger.warning(f"BridgeBox: AMS bus over Bambu limits -- {warn}. Extra "
                                f"units past the limit may not enroll.")

    def set_master(self, master: Any) -> None:
        """
        Remember the AFC_BridgeBox that fabricated this unit.

        :param master: the AFC_BridgeBox instance
        """
        self._master = master

    def apply_learned(self, values: Dict[str, float]) -> None:
        """
        Take the bowden lengths the master resolved for the UID just claimed.

        :param values: afc_bowden_length, afc_unload_bowden_length and bmcu_pull_back in mm; any
        may be missing
        """
        self.afc_bowden_length = (values.get("afc_bowden_length")
                                  or DEFAULT_BOWDEN_MM)
        self.afc_unload_bowden_length = (
            values.get("afc_unload_bowden_length") or self.afc_bowden_length)
        self._bmcu_set_pull = values.get("bmcu_pull_back")
        self._path_adopted = False
        self._tail_paths = {}
        self._load_odom_start = self._load_odom_at_sensor = None
        self._path_wait_load = True

    def hold_lanes(self, records: Optional[Dict[str, Dict[str, Any]]]) -> None:
        """
        Take the lane records the master holds for this claim.

        :param records: lane name -> saved record, as save_vars writes one
        """
        self._held_lanes = {name: dict(rec)
                            for name, rec in (records or {}).items()}

    def claim(self, uid: str, model: str, gcmd: AFCGcmd) -> bool:
        """
        Bind this idle pool unit to a live UID and bring it onto the bus.

        :param uid: the physical AMS's 24-hex UID
        :param model: confirmed/assumed generation (ht/ams1/ams2/boxed)
        :param gcmd: command context a lane re-synced to its extruder runs through
        :return bool: True if the unit is now live on the bridge
        """
        if not self.pool:
            return False
        # A pool unit gets its lanes at the claim.
        self._slot_map = build_slot_map(self.lanes, self.SLOTS_PER_UNIT)
        self.unit_uid = (uid or "").strip().upper() or None
        self.ams_model = model
        # A firmware read is another unit's once the uid differs; the next read is this one's.
        if self.unit_uid != self._fw_uid:
            self.fw_version = self.fw_model = None
        self._firmware_defaults()
        # A spare can change model between claims.
        _spec = _AMS_MODELS.get(model)
        if _spec is None:
            self.logger.warning(f"{self.name}: claimed unknown model {model!r}; "
                                f"assuming NO heater. Known: {', '.join(sorted(_AMS_MODELS))}")
        self.has_heater = (_spec or _AMS_MODELS["ams1"])[0]
        if self._bridge is None:
            bridge = _bridge_mod._BRIDGES.get(self.serial_port)
            if bridge is None:
                self.logger.warning(f"{self.name}: claim found no live BridgeBox on "
                                    f"{self.serial_port}; unit stays offline until restart.")
                return False
            self._bridge = bridge
            bridge.add_listener(self._on_status)
            bridge.add_reconnect_listener(self._on_bridge_reconnect)
        # With unit_uid set and _id_resolved False, _on_status defers every frame, so no frame
        # reaches index 0 before resolution.
        self._id_resolved = False
        # Bay stamps from before the claim are baselined, not applied.
        self._stamp_looked = set()
        # A spare's bay numbers are shared bus addresses, so old latches are another unit's.
        self._spoolman_latched = set()
        self._scanned_bays = set()
        self._reset_connection_state()
        self._reset_lookup_state()
        # The bays _prev_present remembers may be another unit's.
        self._prime_waiting = False
        self._seed_present_seen = False
        self.pool = False
        self.arriving = not self._prep_seen
        # As PREP does at boot.
        self._afc_owned = set()
        try:
            self._apply_held_lanes(gcmd)
        except Exception as e:
            self.logger.warning(f"{self.name}: claim could not restore the saved "
                                f"lane records: {e}")
            self.logger.debug(f"{self.name}: restoring the records failed",
                              traceback=traceback.format_exc())
        # Once resolved, this re-seeds the lanes and replays _announce_unit at the real index.
        self._resolve_uid_index(0)
        self._announce_unit()
        # So bays present at the claim form the baseline instead of re-reading as fresh inserts.
        self.afc.reactor.register_callback(lambda et: self._prime_scan_baseline(gcmd="callback"),
                                           self.afc.reactor.monotonic() + 8.0)
        if (self.unit_uid
            and self._uid_watch_timer is None):
            self._uid_watch_timer = self.afc.reactor.register_timer(
                self._uid_watch_tick, self.afc.reactor.monotonic() + 30.0)
        # One toolhead per chain, so one engage, after the index resolves and PREP has run.
        if self._detector_timer is None:
            self._detector_timer = self.afc.reactor.register_timer(
                self._detector_tick, self.afc.reactor.monotonic() + self.follow_poll_interval)
        self._loaded_restore_done = False
        self._loaded_restore_tries = 0
        self.afc.reactor.register_callback(
            lambda et: self._restore_loaded_follower(gcmd="callback"),
            self.afc.reactor.monotonic() + 8.0)
        self.logger.debug(f"{self.name}: claimed UID {self.unit_uid} as {model} "
                          f"and brought online live (ams_index={self.ams_index}).")
        return True

    def release(self) -> None:
        """
        Reverse claim(): drop off the bus and return to the idle pool state so the object can be
        reclaimed by a different UID without a restart.
        """
        if self._bridge is not None:
            self._drop_scan_cycle()
            self._bridge.remove_listener(self._on_status)
            self._bridge.remove_reconnect_listener(self._on_bridge_reconnect)
        self._bridge = None
        self.unit_uid = None
        self._id_resolved = False
        # The master holds the lanes' records from here (AFC_BridgeBox._bay_records).
        self._held_lanes = {}
        # Or a get_status/PREP read shows the old unit's spools before _adopt_index re-seeds them.
        self._slots = [{} for _ in range(self.SLOTS_PER_UNIT)]
        self._held_scans = {}
        self._scan_sent = {}
        self._scan_t0 = [None] * self.SLOTS_PER_UNIT
        self._scan_notag = [False] * self.SLOTS_PER_UNIT
        self._reset_dry_state()
        # The next claim may be another unit, whose measurements count from the same numbers.
        self._meas_seen = {}
        self._meas_baselined = set()
        for slot in range(self.SLOTS_PER_UNIT):
            self._measure.forget_spool(slot)
        self.pool = True
        self.arriving = False

    def _resolve_uid_index(self, tries: int) -> None:
        """
        Pin ams_index to the chain index currently carrying ``unit_uid``.

        :param tries: retry counter
        """
        if (self._bridge is None
            or not self.unit_uid):
            return
        self._bridge.send({"cmd": "chain"})
        # The reply lands on the read thread, so chain_uids() on this tick sees the old map.
        self.afc.reactor.register_callback(lambda et: self._match_uid_index(tries),
                                           self.afc.reactor.monotonic() + 0.6)

    def _match_uid_index(self, tries: int) -> None:
        """
        Match ``unit_uid`` against the cached chain map (populated by the earlier ``chain`` request)
        and adopt its index; retry the whole request if the map isn't ready yet.

        :param tries: retry counter
        """
        if (self._bridge is None
            or not self.unit_uid):
            return
        uids = self._bridge.chain_uids()
        idx = uids.index(self.unit_uid) if self.unit_uid in uids else -1
        if idx >= 0:
            self._adopt_index(idx)
            return
        # Enrollment after a Pico reboot can take tens of seconds with a full chain.
        if tries < 40:
            self.afc.reactor.register_callback(lambda et: self._resolve_uid_index(tries + 1),
                                               self.afc.reactor.monotonic() + 1.5)
        else:
            self.logger.warning(f"{self.name}: unit_uid {self.unit_uid} never appeared "
                                f"on the chain ({uids}); check the unit_uid value against "
                                f"AFC_BAMBU_UIDS. Holding chain index {self.ams_index}.")

    def _adopt_index(self, idx: int) -> None:
        """
        Adopt chain index ``idx`` as this unit's ams_index (UID-resolved) and re-key everything
        derived from it: the drying id, the firmware's polled unit count and HT flag, and this
        unit's cached slot data (anything cached under the old index belongs to another physical
        unit and must never seed this unit's lanes).

        :param idx: The chain index carrying this unit's unit_uid
        """
        old = self.ams_index
        was_resolved = self._id_resolved
        self._id_resolved = True
        # Every unit starts at index 0, so the first confirmation clears the cache even unchanged.
        if (idx == old
            and not was_resolved):
            self._slots = [{} for _ in range(self.SLOTS_PER_UNIT)]
            self._presence_ok = False
            self._presence_wait_said = False
            self._bridge.send({"cmd": "status"})
        if idx == old:
            # Re-confirmed on every resolve and reconnect.
            self.logger.debug(f"{self.name}: UID {self.unit_uid} confirmed at "
                              f"ams_index {idx}")
            self._send_ht_flag(self._bridge)  # the Pico may have rebooted
            self._send_unit_model(self._bridge)
            self._send_mc_addr(self._bridge)
            if self._announce_deferred:
                self._announce_deferred = False
                self._announce_defer_t0 = 0.0
                self._announce_defer_warned = False
                self._announce_unit()
            return
        self.ams_index = idx
        self.dry_ams_id = mc_id_for_index(idx)
        self._slots = [{} for _ in range(self.SLOTS_PER_UNIT)]
        self._presence_ok = False
        self._presence_wait_said = False
        self._bridge.send({"cmd": "units", "n": idx + 1})
        # So the firmware arms the insert-edge scan on the right unit.
        if (self._is_ht()
            and not self._other_ht_at(old)):
            self._bridge.send({"cmd": "htunit", "unit": old, "on": 0})
        self._send_ht_flag(self._bridge)
        self._send_unit_model(self._bridge)
        self._send_mc_addr(self._bridge)
        self._bridge.send({"cmd": "status"})
        self.logger.debug(f"{self.name}: pinned to UID {self.unit_uid} at "
                          f"chain index {idx} (was ams_index {old})")
        if self._announce_deferred:
            self._announce_deferred = False
            self._announce_defer_t0 = 0.0
            self._announce_defer_warned = False
            self._announce_unit()

    def _other_ht_at(self, idx: int) -> bool:
        """
        Whether another AMS HT of this bridge is known to be at a chain index.

        :param idx: The chain index
        :return bool: True if one is, so its HT flag must stay
        """
        return any(unit is not self
                   and unit._bridge is self._bridge
                   and unit._id_resolved
                   and unit.ams_index == idx
                   and unit._is_ht()
                   for _name, unit in self.printer.lookup_objects("AFC_BambuAMS"))

    def _resolve_uid_blocking(self, timeout: float = 30.0) -> bool:
        """
        Resolve ``unit_uid`` -> ams_index synchronously, pausing the reactor until the chain map
        arrives (or ``timeout``). A bridge that is not connected is not waited for: its reconnect
        resolves the UID.

        :param timeout: Max seconds to wait for the chain map
        :return bool: True if the UID was resolved
        """
        if (self._bridge is None
            or not self.unit_uid):
            return False
        reactor = self.afc.reactor
        end = reactor.monotonic() + timeout
        last_req = -10.0
        while (reactor.monotonic() < end
               and self._bridge.is_connected()):
            now = reactor.monotonic()
            if now - last_req >= 1.0:
                last_req = now
                self._bridge.send({"cmd": "chain"})
            uids = self._bridge.chain_uids()
            if self.unit_uid in uids:
                self._adopt_index(uids.index(self.unit_uid))
                return True
            reactor.pause(now + 0.25)
        # A slow chain at startup is expected.
        self.logger.debug(f"{self.name}: unit_uid {self.unit_uid} not on the "
                          f"chain yet (chain so far: {self._bridge.chain_uids() or 'empty'}); "
                          f"holding chain index {self.ams_index} until it appears "
                          f"(background retry)")
        self.afc.reactor.register_callback(lambda et: self._resolve_uid_index(0),
                                           self.afc.reactor.monotonic() + 2.0)
        return False

    def _announce_unit(self) -> None:
        """
        Push this unit's per-unit firmware config: the polled-unit count and the HT flag.
        """
        if self._bridge is None:
            return
        # Until unit_uid resolves or a spare is claimed, any registration lands on index 0.
        if ((self.unit_uid
             or self.pool)
            and not self._id_resolved):
            self._announce_deferred = True
            # Waiting for the chain map at boot is normal.
            if not self._announce_defer_t0:
                self._announce_defer_t0 = self.afc.reactor.monotonic()
            if self.unit_uid:
                self.logger.debug(f"{self.name}: chain index not resolved yet (UID "
                                  f"{self.unit_uid}); holding this unit's registrations until "
                                  f"the chain map arrives")
            return
        if self._is_lite():
            # The AMS Lite only needs its bus variant, which a rebooted bridge forgets.
            self._bridge.send({"cmd": "variant", "set": "lite"})
            self._bridge.send({"cmd": "units", "n": 1})
            return
        self._bridge.send({"cmd": "units", "n": self.ams_index + 1})
        self._send_ht_flag(self._bridge)
        self._send_unit_model(self._bridge)
        self._send_mc_addr(self._bridge)
        self._bridge.send({"cmd": "armms", "ms": int(FOLLOW_ARM_MS)})

    def _on_bridge_reconnect(self) -> None:
        """
        The serial link came back, which usually means the Pico rebooted (reflash, power-cycle,
        replug): the firmware's unit count and HT flags are gone and the chain may have re-enrolled
        in a different order.
        """
        if self._bridge is None:
            # Released before its turn on the reactor.
            return
        # A measurement taken while the link was down is baselined, not applied.
        self._stamp_looked = set()
        # A rebooted Pico reports bays empty before its first poll.
        self._reset_connection_state()
        # A bay occupied before that the first real answer calls empty was emptied.
        self._seed_present_seen = True
        self._scans_to_check = True
        # No Pico reboot on reconnect: a watchdog reboot can take a USB-CAN adapter down.
        self.afc.reactor.register_callback(lambda et: self._announce_after_settle(),
                                           self.afc.reactor.monotonic() + ANNOUNCE_SETTLE_S)

    def _announce_after_settle(self) -> None:
        """
        The announce half of the reconnect handshake, run once the firmware has had
        ANNOUNCE_SETTLE_S to finish booting.
        """
        if self._bridge is None:
            # Released meanwhile.
            return
        self._announce_unit()
        # A spare bay's index is resolved when its unit is claimed.
        if not self.pool:
            self._resolve_uid_index(0)
        self._bridge.send({"cmd": "status"})
        # The rebooted Pico forgot which tray is threaded.
        self.afc.reactor.register_callback(lambda et: self._startup_restore_loaded("callback"),
                                           self.afc.reactor.monotonic() + 1.0)
        self._relink_after_reboot()

    def _print_running(self) -> bool:
        """
        Whether a print is running or paused.

        :return bool: True in a print, and when the print state cannot be read
        """
        try:
            return bool(self.afc.function.in_print())
        except Exception:
            self.logger.debug(f"{self.name}: could not read the print state, taking it as a "
                              f"running print", traceback=traceback.format_exc())
            return True

    #: How often a relink that waits for the end of a print looks again, in seconds.
    RELINK_OWED_S = 5.0

    #: A bridge restarted during a print, and its units are relinked once that is over.
    _relink_owed: bool = False

    def _relink_after_reboot(self) -> None:
        """
        Relink the chain when the bridge rebooted under it, not when the link merely dropped. A
        relink takes every unit off the bus, so during a print it waits until the print is over.
        """
        bridge = self._bridge
        if (bridge is None
            or not bridge.consume_reboot()):
            return
        if not self._print_running():
            self._relink_chain(bridge)
            return
        self.logger.info(f"{self.name}: the BridgeBox restarted during the print. Its AMS units "
                         f"may show a fault until the print ends, then they are linked again by "
                         f"themselves.")
        if not self._relink_owed:
            self._relink_owed = True
            self._relink_when_idle(bridge)

    def _relink_when_idle(self, bridge: Any) -> None:
        """
        Relink the chain once no print, filament move or scan is running and the link is up, looking
        again every RELINK_OWED_S until then.

        :param bridge: the bridge that restarted
        """
        reactor = self.afc.reactor
        if (self._print_running()
            or self._afc_motion_busy()
            or bridge.bus_taken("relink", reactor.monotonic())
            or not bridge.is_connected()):
            reactor.register_callback(lambda et: self._relink_when_idle(bridge),
                                      reactor.monotonic() + self.RELINK_OWED_S)
            return
        self._relink_owed = False
        self._relink_chain(bridge)

    def _relink_chain(self, bridge: Any) -> None:
        """
        Send the relink a restarted bridge needs, and have every unit announce itself again after
        it.

        :param bridge: the bridge that restarted
        """
        self.logger.debug(f"{self.name}: BridgeBox rebooted -- relinking the chain so "
                          f"the units drop their park (they lost their master mid-frame)")
        bridge.send({"cmd": "relink"})
        # The relink deregisters every unit.
        self.afc.reactor.register_callback(lambda et: bridge.replay_reconnect_listeners(),
                                           self.afc.reactor.monotonic() + RELINK_SETTLE_S)

    def _uid_watch_tick(self, eventtime: float) -> float:
        """
        Periodic chain self-heal: request the chain map, then verify (after the async reply lands)
        that unit_uid still sits at our ams_index.

        :param eventtime: Reactor event time
        :return float: next wake time (30s cadence)
        """
        if (self._bridge is not None
            and self.unit_uid):
            self._bridge.send({"cmd": "chain"})
            self.afc.reactor.register_callback(lambda et: self._uid_watch_check(),
                                               self.afc.reactor.monotonic() + 0.8)
        return eventtime + 30.0

    def _uid_watch_check(self) -> None:
        """
        Adopt a moved chain index (unit re-enrolled mid-session); quiet no-op when the pin still
        matches.
        """
        try:
            uids = self._bridge.chain_uids() if self._bridge else []
            if self.unit_uid in uids:
                idx = uids.index(self.unit_uid)
                if idx != self.ams_index:
                    self.logger.warning(f"{self.name}: chain moved mid-session -- UID "
                                        f"{self.unit_uid} now at index {idx} (was "
                                        f"{self.ams_index}); re-pinning")
                    self._adopt_index(idx)
                elif not self._id_resolved:
                    # Only the config default: adopt so held registrations go out.
                    self._adopt_index(idx)
        except Exception:
            self.logger.debug(f"{self.name}: could not check the chain index",
                              traceback=traceback.format_exc())

    def _follower_owned(self) -> bool:
        """
        Whether a move, a stall or the user decides about the follower right now, so nothing else
        may switch it on.

        :return bool: True during a load or an unload, while a stall holds the follower off, and
        once it was switched off by hand
        """
        return bool(self._load_in_progress
                    or self._unload_in_progress
                    or self._follow_fault_hold
                    or self._follow_manual_off)

    def _startup_restore_loaded(self, gcmd: AFCGcmd) -> bool:
        """
        Re-assert the AMS loaded/follower state for lanes tool-loaded at boot or when the link comes
        back, unless something else owns the follower.

        :param gcmd: command context the lane select runs through
        :return bool: True when a lane's follower was engaged
        """
        if (self._bridge is None
            or self._follower_owned()):
            return False
        engaged = False
        for lane in self.lanes.values():
            if (not lane.tool_loaded
                or not self._may_follow(lane)):
                continue
            # Routine on every restart with a lane loaded.
            self.logger.debug(f"{self.name}: {lane.name} loaded at startup, "
                              f"re-asserting AMS loaded state + follower")
            self._engage_follower(lane, gcmd)
            engaged = True
        return engaged

    def _restore_loaded_follower(self, _et: Optional[float] = None, *, gcmd: AFCGcmd) -> bool:
        """
        One-shot: re-engage the follower for the lane AFC records as tool-loaded.

        :param _et: reactor time when run as a callback (unused)
        :param gcmd: command context the lane select runs through
        :return bool: True when this call engaged the follower (this unit owns the loaded lane and
        could be addressed); False when it latched with nothing to engage, is already latched, left
        a retry due, or something else owns the follower
        """
        if self._loaded_restore_done:
            return False
        # Not addressable yet: retry a bounded number of times rather than miss the restore.
        if (self._bridge is None
            or not self._id_resolved):
            tries = self._loaded_restore_tries
            if tries < 6:
                self._loaded_restore_tries = tries + 1
                self.afc.reactor.register_callback(
                    lambda et: self._restore_loaded_follower(gcmd="callback"),
                    self.afc.reactor.monotonic() + 3.0)
            else:
                self._loaded_restore_done = True
            return False
        loaded = {ext.lane_loaded for ext in self.afc.tools.values()}
        # A lane the master gave this unit in place of another carries that unit's filament, unless
        # this claim's own record says so.
        mine = [lane for lane in self.lanes.values()
                if lane.name in loaded
                and not self._lane_was_moved(lane.name)
                and (lane.tool_loaded
                     or self._toolhead_record_is_mine(lane.name))]
        self._loaded_restore_done = True
        self._loaded_restore_at = self.afc.reactor.monotonic()
        if not mine:
            return False
        for lane in mine:
            lane.tool_loaded = True  # repair from AFC's record
        # Engages the tray (mode:4) once.
        if not self._guarded("restoring the follower", self._startup_restore_loaded, gcmd):
            return False
        self.logger.debug(f"{self.name}: restored the follower for "
                          f"{', '.join(lane.name for lane in mine)} (AFC records it loaded to "
                          f"the toolhead) -- mode:4, one-shot.")
        return True

    def restore_follower_on_return(self, since: float, gcmd: AFCGcmd) -> bool:
        """
        Run the loaded-lane follower restore again for a claimed unit that went off the chain and
        came back.

        :param since: reactor time the unit's settled online run began
        :param gcmd: command context the lane select runs through
        :return bool: True when this unit engaged the follower; False when it does not own the
        loaded lane, stands aside, or left the restore to retry until its index resolves
        """
        if (self.pool
            or self._bridge is None):
            return False
        if not self._loaded_restore_done:
            return False
        at = self._loaded_restore_at
        if (at is not None
            and at >= since):
            return False
        if self._follower_owned():
            return False
        self._loaded_restore_done = False
        self._loaded_restore_tries = 0
        return self._restore_loaded_follower(gcmd=gcmd)

    def _engage_follower(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Put a tool-loaded lane's AMS tray into mode:4 and hold it (follower).

        :param lane: A lane whose filament is threaded to the toolhead
        :param gcmd: command context the lane select runs through
        """
        self.bridge_finish(lane)  # mode-07
        self.select_lane(lane, gcmd=gcmd)  # mode-09 -> mode:4
        self.set_feed_assist(lane, True)  # hold mode:4 via AP2 sync

    def _bridge_may_be_late(self) -> bool:
        """
        Whether this unit's bridge may come up after Klipper does.

        :return bool: True for a tcp:// endpoint or a chain's auto key
        """
        return (str(self.serial_port or "").strip().lower().startswith("tcp://")
                or self.serial_port in _bridge_mod._AUTO_FINDERS)

    def _open_serial(self) -> Any:
        """
        Open the link to the Pico (pyserial imported lazily).

        :return Any: an open port, pyserial-shaped either way
        """
        spec = str(self.serial_port or "")
        if spec.strip().lower().startswith("tcp://"):
            host, port = TcpPort.parse(spec)
            # Logged before the connect, which can raise.
            _say = self.logger.info if not self._tcp_said else self.logger.debug
            self._tcp_said = True
            _say(f"{self.name}: BridgeBox over the network at tcp://{host}:{port}")
            # Every send() runs on a reactor timer, so a far end that stops reading must time out.
            return TcpPort(host, port, timeout=0.1, write_timeout=0.5, key=self.tcp_key)
        import serial
        # A Pico busy on the AMS bus stops draining its CDC.
        return serial.Serial(_bridge_mod.usb_port(self.serial_port), self.baud, timeout=0.1,
                             write_timeout=0.5)

    def _make_logo(self, error: bool) -> str:
        """
        Build the PREP summary logo for this unit (house-style aligned box).

        :param error: Whether to build the error variant
        :return str: the logo text PREP prints after testing the unit's lanes
        """
        builder = _ams_box_logo_error if error else _ams_box_logo
        # A 1-slot AMS HT draws one bay, not four.
        return builder("BambuAMS", self.unit_slots, self.name)

    def system_Test(self, cur_lane: Any, delay: float, assignTcmd: bool,
                    enable_movement: bool, gcmd: AFCGcmd) -> bool:
        """
        PREP-time lane test: read the bay's sensors, keep what AFC restored.

        :param cur_lane: The lane to test
        :param delay: Prep delay between lanes (unused; no motion here)
        :param assignTcmd: Whether to (re)assign the lane's T-command
        :param enable_movement: Movement-enable flag (unused; no stepper)
        :param gcmd: command context the LED macros run through
        :return bool: True unless the bridge could not be created at all
        """
        msg = ''
        succeeded = True
        latest = self._bridge.latest_status() if self._bridge else None
        if self._bridge is None:
            msg = '<span class=error--text>BRIDGEBOX NOT CONNECTED</span>'
            succeeded = False
            self.lane_not_ready(cur_lane, gcmd)
        else:
            slot = self._slot_of(cur_lane)
            info = self._slots[slot] if slot is not None else {}
            prep, staged, live, msg = prep_lane_state(
                info, cur_lane.tool_loaded, self._unit_online(latest),
                fallback_material=cur_lane.material)
            cur_lane.prep_state = prep
            cur_lane.loaded_to_hub = staged
            if self._is_virtual_hub(cur_lane):
                cur_lane._load_state = bool(self._hub_reads_filament(info))
            elif self._is_lite():
                # An AMS Lite lane has no load switch.
                cur_lane._load_state = bool(prep)
            if not prep:
                self.lane_not_ready(cur_lane, gcmd)
                cur_lane.status = AFCLaneState.NONE
            else:
                # A present spool is staged (no separate load sensor), as AFC_ACE does.
                self.lane_loaded(cur_lane, gcmd=gcmd)
                cur_lane.status = AFCLaneState.LOADED
                self.lane_illuminate_spool(cur_lane)
                if (cur_lane.tool_loaded
                    and cur_lane.extruder_obj.lane_loaded == cur_lane.name):
                    self._prep_tooled_lane(cur_lane, self.afc.current, gcmd)
                # AFC_prep does not restore sub_type.
                self._restore_sub_type(cur_lane)
                if (cur_lane.material
                    or cur_lane.spool_id):
                    self._afc_owned.add(slot)
                else:
                    self._surface_slot_info(cur_lane, info, gcmd)
        self._prep_seen = True
        if assignTcmd:
            # A unit claimed before PREP already has its T#.
            from extras.AFC_BridgeBox import assign_pool_tcmd
            self._guarded(f"giving {cur_lane.name} its T#", assign_pool_tcmd, cur_lane, self.afc)
        cur_lane.send_lane_data()
        cur_lane.do_enable(False)
        self.logger.info(f"{cur_lane.name} tool cmd: {cur_lane.map_to_string()} {msg}")
        cur_lane.set_afc_prep_done()
        return succeeded

    def _on_status(self, obj: dict) -> None:
        """
        Reactor callback: fold this unit's slice of a bridge status frame onto the lanes.

        :param obj: A decoded bridge status event
        """
        try:
            # A pooled or released unit may still hold a listener a bridge could not drop.
            if self.pool:
                return
            # Until the UID resolves every unit would match unit 0.
            if (self.unit_uid
                and not self._id_resolved):
                return
            self._bridge.name_unit(self.ams_index, self.name)
            # Only some frames carry the give-up byte (byte[19] == 0x07).
            if self._unit_state(obj) == self.AMS_STATE_STALLED:
                self._declared_since_fault = True
            self._track_odom(obj)
            # The firmware re-enrolls on a bus hiccup in discovery order.
            if self.unit_uid:
                uids = self._bridge.chain_uids()
                if (uids
                    and self.unit_uid in uids):
                    live = uids.index(self.unit_uid)
                    if live != self.ams_index:
                        self.logger.warning(f"{self.name}: chain re-enrolled -- "
                                            f"UID {self.unit_uid} moved from index "
                                            f"{self.ams_index} to {live}; re-adopting")
                        self._adopt_index(live)
                        return
            self._track_dry_countdown(obj)
            # A just-booted Pico reports every bay empty until its first presence poll.
            if not self._presence_known(obj):
                self._booted_under_us = True
                if not self._presence_wait_said:
                    self._presence_wait_said = True
                    self.logger.debug(f"{self.name}: the BridgeBox has not polled "
                                      f"this unit's bays yet; keeping the lanes as they are")
                return
            self._presence_ok = True
            if self._seed_present_seen:
                self._seed_present_seen = False
                self._present_seen.update(i for i, p in enumerate(self._prev_present) if p)
            self._read_slots(obj)
            # A scan running when the bridge restarted died with it.
            if (self._booted_under_us
                or self._scans_to_check):
                rebooted = self._booted_under_us
                self._booted_under_us = False
                self._scans_to_check = False
                self._close_scans_the_bridge_lost(rebooted)
            self._insert_skipped.update(slot for unit, slot in obj.get("insskip", ())
                                        if unit == self.ams_index)
            self._sync_lanes("callback")
            if self._prime_waiting:
                self._prime_scan_baseline(gcmd="callback")
        except Exception as e:
            self._log_fault("reading the unit's status", e)

    def _close_scans_the_bridge_lost(self, rebooted: bool) -> None:
        """
        End the tag scans a bridge restart killed, leaving their lanes alone.

        :param rebooted: the bridge was seen booting (frames from before its first presence poll);
        otherwise a scan counter that went BACKWARDS is what shows the bridge restarted
        """
        killed = []
        for slot, began in enumerate(self._scan_t0):
            seq, base = self._slots[slot].get("scan_seq"), self._scan_seq0.get(slot)
            if (began is not None
                and (rebooted
                     or (seq is not None
                         and base is not None
                         and seq < base))):
                killed.append(slot)
        if (rebooted
            or killed):
            self._drop_scan_cycle()
        for slot in killed:
            self._release_scan_hold(slot)
            self._scan_seq0.pop(slot, None)
            self._cycle_end_seen.pop(slot, None)
            name = self._bay_name(slot)
            self.logger.info(f"{self.name}: the BridgeBox restarted during the tag scan of "
                             f"{name}, which ended the scan; {name} is left as it is. Run "
                             f"AFC_BAMBU_SCAN LANE={name} to scan it again")

    #: How long scan priming waits on the firmware's re-read of bays occupied at boot.
    PRIME_REREAD_WAIT_S = 30.0

    def _rereads_owed(self) -> bool:
        """
        Whether scan priming should still wait on a re-read the firmware owes.

        :return bool: True while an occupied bay's record is flagged ``reread_pending``, for at most
        PRIME_REREAD_WAIT_S
        """
        slots = self._slots
        n = min(len(slots), self.unit_slots)
        owed = any(slots[i]
                   and slots[i].get("present")
                   and slots[i].get("reread_pending") for i in range(n))
        if not owed:
            self._reread_wait_t0 = None
            return False
        now = self.afc.reactor.monotonic()
        t0 = self._reread_wait_t0
        if t0 is None:
            self._reread_wait_t0 = now
            return True
        return (now - t0) < self.PRIME_REREAD_WAIT_S

    def _unit_entry(self, latest: Optional[dict]) -> Optional[dict]:
        """
        This unit's entry in a status frame's per-unit list.

        :param latest: A bridge status frame, or None before the first
        :return dict: the entry, or None if the frame lists no such unit
        """
        for u in (latest or {}).get("units") or []:
            if (isinstance(u, dict)
                and u.get("n") == self.ams_index):
                return u
        return None

    def _presence_known(self, obj: dict) -> bool:
        """
        Whether a status frame's bays say anything about THIS unit's bays.

        :param obj: A bridge status frame
        :return bool: False only when the frame shows the bridge has not yet had a presence reply
        from this unit
        """
        units = obj.get("units")
        if (not isinstance(units, list)
            or not units):
            return True
        mine = self._unit_entry(obj)
        # A restarted BridgeBox polls only the units it has been told of.
        return (mine is not None
                and mine["preslen"] > 0)

    def _unit_online(self, latest: Optional[dict]) -> bool:
        """
        Whether THIS unit's AMS is online in a bridge status frame.

        :param latest: A bridge status dict (or None)
        :return bool: True if this ams_index's unit reports online
        """
        # An idle pool bay keeps the default ams_index 0 and would read another unit's online flag.
        if self.pool:
            return False
        if not latest:
            return False
        u = self._unit_entry(latest)
        if u is not None:
            return bool(u.get("online"))
        return bool(latest.get("online"))

    #: op-04 reply byte[19].
    AMS_STATE_STALLED = 0x07
    #: The narration's `state:[67]`.
    AMS_STATES_FAULTED = (0x06, 0x07)

    #: How long STALLED must hold before a load hands over to recovery.
    STALL_LATCH_S = 10.0

    #: One stall arrives as several reports, and each would raise again once the hold lifts.
    FAULT_QUIET_S = 5.0
    #: An AMS 2 recovers by itself after 55-60 s, ending with a "state:6" report.
    ASSIST_TIMEOUT_LATCH_S = 90.0

    def _unit_state(self, latest: Optional[dict]) -> Optional[int]:
        """
        THIS unit's reported state from a bridge status frame.

        :param latest: A bridge status dict (or None)
        :return int: the state byte, or None if this unit has not reported one
        """
        if self.pool:
            return None
        if not latest:
            return None
        u = self._unit_entry(latest)
        if u is None:
            return None
        st = u.get("ustate")
        return None if (st is None
                        or st == 0xFF) else int(st)

    #: A working AMS swings nearly the whole tube.
    ODOM_MOVED_MM = 200.0

    def _track_odom(self, obj: dict) -> None:
        """
        Record the range the AMS's odometer covers while a fault is pending or a load runs.

        :param obj: A decoded bridge status event
        """
        fault = self._follow_fault_hold
        load = self._load_in_progress
        if (not fault
            and not load):
            return
        u = self._unit_entry(obj)
        v = u.get("odom") if u is not None else None
        if (v is None
            or int(v) == -1):  # firmware's unknown sentinel
            return
        mm = float(v)
        if fault:
            lo, hi = self._odom_lo, self._odom_hi
            self._odom_lo = mm if lo is None else min(lo, mm)
            self._odom_hi = mm if hi is None else max(hi, mm)
        if (load
            and self._load_odom_slot in (None, u.get("seltray"))):
            if self._is_lite():
                # It counts down as it feeds.
                mm = -mm
            lo, hi = self._load_odom_lo, self._load_odom_hi
            if (lo is not None
                and lo == hi
                and mm < lo):
                # The last load's reading until here: a boxed unit starts a new feed at 0.
                lo = hi = None
            self._load_odom_lo = mm if lo is None else min(lo, mm)
            self._load_odom_hi = mm if hi is None else max(hi, mm)

    def _odom_span_mm(self) -> Optional[float]:
        """
        How far the odometer ranged since the fault, in mm, or None.

        :return float: the span, or None if we never got two readings
        """
        if (self._odom_lo is None
            or self._odom_hi is None):
            return None
        return self._odom_hi - self._odom_lo

    def _load_odom_span_mm(self) -> Optional[float]:
        """
        How far the odometer ranged during the current load, in mm, or None.

        :return float: the span, or None if we never got two readings
        """
        if (self._load_odom_lo is None
            or self._load_odom_hi is None):
            return None
        return self._load_odom_hi - self._load_odom_lo

    def _fed_out_mm(self) -> Optional[float]:
        """
        How far a boxed unit has fed in the current load, once that is more than any tube is long.

        :return float: the distance in mm, or None while the filament can still arrive
        """
        if (self._is_lite()
            or self._is_bmcu()):
            return None
        # The odometer keeps the last load's reading until the unit starts the new feed at 0.
        start, now = self._load_odom_lo, self._odom_now_mm()
        if (start is None
            or now is None
            or now - start < BOXED_FED_OUT_MM):
            return None
        return now - start

    def _jam_location(self, span: Optional[float] = None) -> str:
        """
        Say where the jam is, from how far the AMS moved filament.

        :param span: the range to judge, in mm
        :return str: an operator-facing sentence, or "" if we cannot tell
        """
        if span is None:
            span = self._odom_span_mm()
        if span is None:
            return ""
        if span >= self.ODOM_MOVED_MM:
            return (f"The AMS moved filament {span:.0f}mm during the attempt "
                    f"and it still did not reach the toolhead, so the blockage "
                    f"is DOWNSTREAM OF THE AMS -- the bowden or the toolhead, not the spool.")
        return (f"The AMS moved filament only {span:.0f}mm during the attempt, "
                f"so the blockage is AT THE AMS -- check the spool for a "
                f"tangle and the bay for a snag.")

    def _check_unit_stalled(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Raise a fault when the unit itself reports it has stalled.

        :param lane: The lane currently followed
        :param gcmd: command context the pause runs through
        :return bool: True if a fault was raised
        """
        if (not self.fault_detect
            or self._bridge is None):
            return False
        if (self._unload_in_progress
            or self._drying):
            return False
        state = self._unit_state(self._bridge.latest_status())
        if state != self.AMS_STATE_STALLED:
            self._stalled_seen = False
            return False
        if self._stalled_seen:
            return False
        self._stalled_seen = True
        if self._fault_quiet():
            return False
        if self._overfeed_active():
            return False
        if self._take_overfeed(lane):
            return False
        msg = (f"{self.name}: the AMS reports it has STALLED "
               f"(state {state}) on {lane.name} -- the spool is likely tangled "
               f"or the path jammed. Clear the snag.")
        self._raise_ams_fault(lane, msg, gcmd=gcmd)
        return True

    @staticmethod
    def _is_virtual_hub(lane: Any) -> bool:
        """
        Return whether the lane's hub is a virtual (pinless) hub.

        :param lane: Lane whose hub to inspect
        :return bool: True when the lane has a hub that reports is_virtual_pin()
        """
        hub = lane.hub_obj
        return (hub is not None
                and hasattr(hub, 'is_virtual_pin')
                and hub.is_virtual_pin())

    @staticmethod
    def _splitter_switch(lane: Any) -> Any:
        """
        The lane's hub when it has a switch of its own: on an AMS Lite, the switch at the splitter
        where its trays meet.

        :param lane: Lane whose hub to inspect
        :return: the AFC_hub, or None for hub: direct, a virtual hub or a hub with no switch_pin
        """
        hub = lane.hub_obj
        if (hub is None
            or not hasattr(hub, 'is_virtual_pin')
            or hub.is_virtual_pin()
            or not getattr(hub, 'switch_pin', None)):
            return None
        return hub

    # A load, unload, eject, or error owns the lane's status.
    _ACTIVE_STATES = (AFCLaneState.TOOL_LOADED, AFCLaneState.TOOL_LOADING,
                      AFCLaneState.TOOL_UNLOADING, AFCLaneState.EJECTING, AFCLaneState.ERROR)

    def _sync_pathload(self) -> None:
        """
        Tell the bridge when a lane of this unit goes into or leaves a toolhead.
        """
        bridge = self._bridge
        sent = self._pathload_sent
        if (bridge is None
            or sent is None):
            return
        want = 1 if _lane_in_toolhead(self) is not None else 0
        if want == sent:
            return
        bridge.send({"cmd": "pathload", "unit": self.ams_index, "on": want})
        self._pathload_sent = want

    def _chain_lane_in_toolhead(self) -> Any:
        """
        A lane in a toolhead on another unit of this unit's chain.

        :return: the first such lane, or None
        """
        bridge = self._bridge
        if bridge is None:
            return None
        for _, unit in self.printer.lookup_objects("AFC_BambuAMS"):
            if (unit is self
                or unit._bridge is not bridge):
                continue
            lane = _lane_in_toolhead(unit)
            if lane is not None:
                return lane
        return None

    def _sync_lanes(self, gcmd: AFCGcmd) -> None:
        """
        Push cached slot state onto each mapped lane (OpenAMS-style).

        :param gcmd: command context the LED macros and a runout run through
        """
        self._sync_pathload()
        self._take_narrated_percent()
        self._end_scan_cycle()
        for name, slot in self._slot_map.items():
            lane = self.lanes.get(name)
            if lane is None:
                continue
            info = self._slots[slot]
            if not info:
                continue
            present = info.get("present", False)
            # A spool put in behind a tail still printing is not the filament at the toolhead.
            lane.prep_state = (present
                               and not lane.tail_pending)
            # Before any gate and the insert edge, so a window opened here cannot exempt the stamp.
            self._baseline_meas_stamp(slot, info)
            # Once the bay's sequence runs below the departed stamp, the counter restarted.
            if (slot in self._meas_departed
                and info.get("meas_seq") is not None
                and info["meas_seq"] < self._meas_departed[slot][0]):
                del self._meas_departed[slot]
            self._maybe_auto_scan(slot, present, info, gcmd)
            self._check_runout_drain(slot, info)
            self._check_tail_left(slot, info)
            status = lane.status
            active = status in self._ACTIVE_STATES
            if present:
                # Never rendered as "detected but not loaded". A lane in its
                # toolhead keeps Tooled, as on every other unit.
                lane.loaded_to_hub = True
                if (not active
                    and status not in (AFCLaneState.LOADED, AFCLaneState.TOOLED)):
                    self.lane_loaded(lane, gcmd=gcmd)
                    self.lane_illuminate_spool(lane)
                    lane.status = AFCLaneState.LOADED
            else:
                # So a re-inserted spool re-runs the full load path.
                lane.loaded_to_hub = False
                self._afc_owned.discard(slot)
                # The toolhead sensor ends a tail only for a lane whose status says loaded.
                if (not active
                    and status != AFCLaneState.NONE
                    and not (self.finish_tail_on_runout
                             and lane.tool_loaded)):
                    self.lane_not_ready(lane, gcmd)
                    lane.status = AFCLaneState.NONE
            if self._is_virtual_hub(lane):
                lane._load_state = bool(self._hub_reads_filament(info))
            elif self._is_lite():
                # No load switch on an AMS Lite lane, and the pinless default reads loaded.
                lane._load_state = bool(present)
            # A blank lane says nothing before PREP restores the var file.
            if not (self._prep_seen
                    or self.afc.prep_done):
                continue
            # Until the unit answers, the bay still shows the previous spool's record.
            verdict = self._scan_verdict(slot)
            if self._trace_verdict.get(slot) != verdict:
                self._trace_verdict[slot] = verdict
                self.logger.debug(f"{self.name}: slot {slot} scan verdict -> {verdict} "
                                  f"(fw seq={info.get('scan_seq')} res={info.get('scan_res')} | "
                                  f"record: mat={info.get('material') or '-'} "
                                  f"uid={info.get('rfid_uid') or '-'} "
                                  f"present={info.get('present')})")
            if verdict in ("read", "notag"):
                # The unit's answer outranks what AFC restored at boot.
                self._afc_owned.discard(slot)
            if verdict == "waiting":
                continue
            if verdict == "notag":
                # Defaults once; the hold keeps the old profile off.
                if (info.get("material")
                    and info.get("rfid_uid")):
                    # The unit measures anyway, so the hold ends with its scan.
                    if self._scan_in_flight(slot):
                        continue
                    held = self._held_measurements().get(slot)
                    if held:
                        self.logger.debug(f"{self.name}: {lane.name} -- "
                                          f"cycle ended with no new read; already "
                                          f"measured this session ({held}% held), spool unchanged")
                        self._release_scan_hold(slot)
                        self._scan_notag[slot] = False
                        self._surface_slot_info(lane, info, gcmd)
                        continue
                    same = info["rfid_uid"] == self._measure._bound_uid.get(slot)
                    # A late tag wins over defaults.
                    self.logger.debug(f"{self.name}: {lane.name} -- the unit ran "
                                      f"its scan and measure and reported no NEW read"
                                      f"{' (same spool as last time)' if same else ''}; "
                                      f"keeping the tag already on this bay ({info.get('material')}"
                                      f"{' ' + str(info.get('rfid_uid')).upper()}) "
                                      f"for the lane rather than giving it defaults")
                    self._release_scan_hold(slot)
                    self._scan_notag[slot] = False
                    self._surface_slot_info(lane, info, gcmd)
                    continue
                # A boxed unit reads through calibration with none of the auth phrases.
                if info.get("reread_pending"):
                    continue
                if not self._scan_notag[slot]:
                    self._scan_notag[slot] = True
                    self._finalize_scan(slot, gcmd=gcmd)
                # The bind _finalize_scan sent can still attach a spool owed a measurement.
                self._apply_remain_weight(lane, slot)
                continue
            if verdict == "read":
                if (self.profile["quiet_while_measuring"]
                    and self._awaits_percent(slot)):
                    continue
                self._release_scan_hold(slot)
                self._scan_notag[slot] = False
                self._log_tag_readout(lane, info, force=True)
            # A repeat measure of an unchanged spool is verdict "none" but new.
            self._take_stamped_percent(slot, info)
            if (verdict == "none"
                and slot in self._afc_owned):
                # The verdict is "none" for anything the host did not command, so a blank owned lane
                # would never fill from the bay.
                if (lane.material
                    or lane.spool_id):
                    self._fill_missing_variant(lane, info)
                    # This branch skips the automatic Spoolman lookup, the bind's measurement settle
                    # and the summary drain, so all three run here.
                    self._lookup_unbound(lane, info, gcmd)
                    self._apply_remain_weight(lane, slot)
                    self._drain_spool_summary(slot)
                    continue
                self._afc_owned.discard(slot)
            self._surface_slot_info(lane, info, gcmd)
            # A measurement finishes before its record catches up.
            self._drain_spool_summary(slot)

    def _baseline_meas_stamp(self, slot: int, info: dict) -> None:
        """
        Record the measurement stamp a bay carries when the connection starts.

        :param slot: 0-based AMS slot index
        :param info: the bay's normalized slot info
        """
        if slot in self._stamp_looked:
            return
        mseq = info.get("meas_seq")
        # So a record that later gains a stamp is still caught on first sight.
        if mseq is None:
            return
        self._stamp_looked.add(slot)
        mpct = info.get("meas_pct")
        if (not mseq
            or mpct is None
            or self._awaits_percent(slot)):
            return
        prev = self._meas_seen.get(slot)
        self._meas_seen[slot] = (mseq, mpct)
        self._meas_baselined.add(slot)
        if (prev is None
            or prev[1] != mpct):
            self.logger.debug(f"{self.name}: slot {slot} carries measurement "
                              f"{mpct}% (seq {mseq}) from before this connection; recorded, "
                              f"not applied -- the lane keeps what it had")

    def _take_stamped_percent(self, slot: int, info: dict) -> None:
        """
        Give a bay the percent its record carries, once per measurement.

        :param slot: 0-based AMS slot index
        :param info: the bay's normalized slot info
        """
        mseq, mpct = info.get("meas_seq"), info.get("meas_pct")
        if (not mseq
            or mpct is None):
            return
        prev = self._meas_seen.get(slot)
        if (prev is None
            and self._meas_departed.get(slot) == (mseq, mpct)):
            # A presence flap hands back the departed spool's stamp.
            self._meas_seen[slot] = (mseq, mpct)
            self._meas_baselined.add(slot)
            self.logger.debug(f"{self.name}: slot {slot} carries measurement {mpct}% (seq "
                              f"{mseq}) from before its spool came out; recorded, not applied")
            return
        # An AMS 2 stamps an old percent again. The same one is only new where the first was never
        # given to the lane and the bay is being measured, as after a restart.
        if (prev is not None
            and prev[1] == mpct
            and (prev[0] == mseq
                 or slot not in self._meas_baselined
                 or not self._awaits_percent(slot))):
            return
        self._meas_baselined.discard(slot)
        self._meas_seen[slot] = (mseq, mpct)
        if (self._adopt_measured_remain(slot, mpct, "physical AMS measurement", seq=mseq)
            and self._scan_in_flight(slot)):
            self._scan_cycle.percent = False

    def _fill_missing_variant(self, lane: Any, info: dict) -> None:
        """
        Give a boot-restored lane back the variant nothing else can supply.

        :param lane: The AFC lane object
        :param info: Normalized slot info from bridge_slot_to_info
        """
        # Prep may restore sub_type, and a bay's color lands a beat after its material.
        if (lane.sub_type
            and lane.spool_vendor
            and lane.filament_name
            and lane.color):
            return
        tag_material = info.get("material")
        if (not tag_material
            or tag_material.lower() == "unknown"):
            return
        # One bay cannot hold another unit's spool, so a duplicated UID means the record is a copy.
        if self._uid_claimed_elsewhere(info.get("rfid_uid")):
            return
        material, sub_type = _split_bambu_material(tag_material)
        if (lane.material or "").strip().lower() != material.lower():
            return
        # A bay keeps a departed reel's record, so a lane with no spool fills only from a matching
        # color.
        if (lane.spool_id in (None, "", 0)
            and not _lane_color_is_records(lane, info)):
            return
        filled = []
        # A tag with no variant ("PLA" alone) still has a color.
        tag_color = info.get("color")
        if (tag_color
            and not lane.color):
            lane.color = f"#{tag_color}"
            filled.append("color " + lane.color)
        if sub_type:
            if not lane.sub_type:
                lane.sub_type = sub_type
                filled.append("variant " + sub_type)
            if not lane.spool_vendor:
                lane.spool_vendor = BAMBU_BRAND
                filled.append("vendor")
            if not lane.filament_name:
                lane.filament_name = build_filament_name(BAMBU_BRAND, material, sub_type)
                filled.append("name")
        if not filled:
            return
        self.logger.debug(f"{self.name}: {lane.name} -- filling in "
                          f"{' and '.join(filled)} from the bay's record ({tag_material})")
        lane.send_lane_data()
        self.afc.save_vars()

    def _restore_sub_type(self, lane: Any) -> None:
        """
        Give a lane back the variant the var file already holds.

        :param lane: The AFC lane object
        """
        if not lane.sub_type:
            lane.sub_type = str(self._persisted_lane(lane.name).get("sub_type") or "").strip()

    def _persisted_lane(self, lane_name: str) -> dict:
        """
        This lane's record as saved in ``VarFile.unit``, straight off disk.

        :param lane_name: the lane's name, as it appears in the file
        :return dict: the saved record, or {} if there is nothing to read
        """
        if self._held_lanes is not None:
            return dict(self._held_lanes.get(lane_name) or {})
        try:
            with open(f"{self.afc.VarFile}.unit") as fh:
                units = json.load(fh)
        except (OSError, ValueError):
            return {}
        return (units.get(self.name) or {}).get(lane_name) or {}

    def _restore_untagged_defaults(self, claimed_live: bool = False, *, gcmd: AFCGcmd) -> None:
        """
        At startup, give a bay that is present but carries no tag its defaults.

        :param claimed_live: True when this unit was claimed from the pool after PREP ran, so its
        bays may be re-armed for a scan
        :param gcmd: command context the spool assignment is run through
        """
        # The lane's saved record decides.
        for slot in range(min(len(self._slots), self.unit_slots)):
            info = self._slots[slot]
            if (not info
                or not info.get("present")
                or info.get("material")):
                continue
            lane = self._lane_for_slot(slot)
            if lane is not None:
                if lane.spool_id not in (None, "", 0):
                    continue
                if lane.material not in (None, ""):
                    continue
                # The saved record answers this correctly this early.
                saved = self._persisted_lane(lane.name)
                if (saved.get("spool_id") not in (None, "", 0)
                    or saved.get("material") not in (None, "")):
                    continue
            # Nothing knows anything about this spool, so it gets AFC's defaults.
            self._finalize_scan(slot, scanned=False, no_record=True, gcmd=gcmd)
            # The defaults are ours, so a tag the unit hands back later is written over them.
            self._defaulted_bays.add(slot)
            # Not at startup: the Spoolman fetch may be in flight, and an unreadable tag would clear
            # the lane and its Spoolman link.
            if not claimed_live:
                continue
            if (self.auto_scan
                and lane is not None):
                self._held_scans[slot] = SCAN_LATE
                self.logger.debug(f"{self.name}: slot {slot} came up with a spool and no record "
                                  f"of it, so it is scanned")

    def _release_scan_hold(self, slot: int) -> None:
        """
        Close the scan open on ``slot``, so its record surfaces normally again.

        :param slot: 0-based AMS slot index on this unit
        """
        self._scan_t0[slot] = None

    def _open_scan(self, slot: int) -> None:
        """
        Mark a scan as commanded for ``slot`` and arm its backstop.

        :param slot: 0-based AMS slot index on this unit
        """
        self._scan_notag[slot] = False
        self._restored_bays.discard(slot)
        # This releases the boot hold for this bay only.
        self._scanned_bays.add(slot)
        # The answer may have changed since the last lookup.
        self._spoolman_latched.discard(slot)
        self._match_only_bays.discard(slot)
        self._lookup_retry.pop(slot, None)
        self._lookup_refused.pop(slot, None)
        self._measure.forget_misses(self._slots[slot].get("rfid_uid"))
        if self._is_lite():
            # The bridge reads every loaded AMS Lite bay each round, so the record is the bay's own.
            return
        began = self._scan_t0[slot] = self.reactor.monotonic()
        # The verdict is "seq advanced past this", which still fires on an identical re-insert.
        self._scan_seq0[slot] = self._slots[slot].get("scan_seq")
        # A leftover cycle-end arm would let this scan's first cycle-end conclude at once.
        self._cycle_end_seen.pop(slot, None)
        # A new scan invalidates the bay's old measurement.
        self._measure.forget_measurement(slot)
        # For a bridge that stops talking.
        self.afc.reactor.register_callback(lambda et: self._scan_timeout(slot, "callback"),
                                           began + self.SCAN_VERDICT_CAP + 1.0)

    def _scan_timeout(self, slot: int, gcmd: AFCGcmd) -> None:
        """
        Resolve a scan that outlived its backstop, for a unit gone silent.

        :param slot: 0-based AMS slot index on this unit
        :param gcmd: command context the spool assignment is run through
        """
        verdict = self._scan_verdict(slot)
        if (verdict == "read"
            or (verdict == "notag"
                and not self._bridge.is_connected())):
            # With the link down the unit's answer got lost, and the lane keeps what it holds.
            self._release_scan_hold(slot)
        elif (verdict == "notag"
              and not self._scan_notag[slot]):
            self._scan_notag[slot] = True
            self._finalize_scan(slot, gcmd=gcmd)

    def _scan_verdict(self, slot: int) -> str:
        """
        What the unit has said about the scan open on ``slot``.

        :param slot: 0-based AMS slot index on this unit
        :return str: one of "none", "waiting", "read", "notag"
        """
        started = self._scan_t0[slot]
        if started is None:
            return "none"
        if self._tag_read(slot):
            return "read"
        seq = self._slots[slot].get("scan_seq")
        # A bay with no record yet has no sequence.
        if (seq is not None
            and seq != self._scan_seq0.get(slot)):
            # A foreign tag and no tag both get defaults. An AMS 2 can say no tag and carry the tag
            # seconds later.
            if not self._cycle_end_seen.get(slot):
                self._cycle_end_seen[slot] = True
                return "waiting"
            return "notag"
        # The bridge always resolves a scan.
        if self.reactor.monotonic() - started >= self.SCAN_VERDICT_CAP:
            return "notag"
        return "waiting"

    # Longer than a stray presence frame.
    RUNOUT_CONFIRM_S = 1.5

    #: What AFC's own state reads while it loads or unloads a toolhead.
    _AFC_CHANGE_STATES = ("Loading", "Unloading")

    def _bay_ran_out(self, lane: Any) -> bool:
        """
        Whether a lane AFC records at the toolhead has an empty bay behind it.

        :param lane: the lane to check
        :return bool: True if the lane is tool-loaded and its bay reads empty
        """
        slot = self._slot_of(lane)
        if (not lane.tool_loaded
            or slot is None
            or not self._presence_ok
            or not self._slots[slot]):
            return False
        return (not self._slots[slot].get("present")
                or self._inlet_ran_out_at(slot) is not None)

    def _inlet_ran_out_at(self, slot: int) -> Optional[float]:
        """
        When the AMS said a bay's inlet switch cleared, if it still reads so.

        :param slot: 0-based AMS slot index on this unit
        :return float: reactor time of that narration, or None
        """
        if self._bridge is None:
            return None
        heard = self._bridge.tray_switches(self.dry_dev_addr, self.ams_index, slot)
        if heard is None:
            return None
        switches, when = heard
        if (switches & 1
            or when <= self._inserted_at.get(slot, float("-inf"))):
            return None
        return when

    # The bay's hub sensor reads at or below this with no filament past it.
    HUB_EMPTY_MAX = 0xD0
    HUB_EMPTY_MAX_BY_MODEL = {"ams1": 0xCA, "ams2": 0xE0, "ht": 0xCA}
    HUB_CLEAR_S = 2.0
    HUB_UNLOAD_WAIT_S = 5.0

    def _hub_empty_max(self) -> int:
        """
        The highest hub sensor reading that means no filament, for this unit's model
        (HUB_EMPTY_MAX_BY_MODEL).

        :return int: the raw threshold
        """
        return afcBambuAMS.HUB_EMPTY_MAX_BY_MODEL.get(self.ams_model, afcBambuAMS.HUB_EMPTY_MAX)

    def _hub_reads_filament(self, info: dict) -> Optional[bool]:
        """
        What a bay's hub (outlet) sensor says, as the virtual hub's state.

        :param info: the bay's normalized slot record
        :return bool: True with filament past the sensor, False without, None before the bridge has
        a reading (hubv 0 until the unit answers its first presence poll)
        """
        raw = info.get("hub_raw")
        return None if raw is None else raw > self._hub_empty_max()

    def _wait_hub_clear(self, lane: Any, quiet: bool = False) -> bool:
        """
        Wait, after an unload, for the lane's bay hub sensor to read clear.

        :param lane: the lane just unloaded
        :param quiet: skip the warning; the caller reports a full hub itself
        :return bool: True if the hub reads clear (or has no reading); False if it still reads
        filament after HUB_UNLOAD_WAIT_S
        """
        slot = self._slot_of(lane)
        if slot is None:
            return True
        reactor = self.afc.reactor
        end = reactor.monotonic() + self.HUB_UNLOAD_WAIT_S
        while self._hub_reads_filament(self._slots[slot]):
            if reactor.monotonic() >= end:
                if not quiet:
                    raw = self._slots[slot]["hub_raw"]
                    self.logger.warning(f"{self.name}: {lane.name} unloaded but bay {slot + 1}'s "
                                        f"hub sensor still reads filament (0x{raw:02X}); the hub "
                                        f"shows occupied until it clears")
                return False
            reactor.pause(reactor.monotonic() + 0.1)
        return True

    def _check_runout_drain(self, slot: int, info: dict) -> None:
        """
        Stop pushing a lane that ran out once its bay's hub reads empty.

        :param slot: 0-based AMS slot index on this unit
        :param info: the bay's normalized slot record
        """
        lane = self._runout_drain
        drain = (lane is not None
                 and self._slot_of(lane) == slot)
        if not drain:
            # A lane being unloaded empties its bay on purpose.
            if self._unload_in_progress:
                return
            lane = None
            for name, s in self._slot_map.items():
                cand = self.lanes.get(name)
                if (s == slot
                    and cand is not None
                    and self._bay_ran_out(cand)):
                    lane = cand
                    break
            if lane is None:
                return
        raw = info.get("hub_raw")
        if (raw is None
            or raw > self._hub_empty_max()):
            self._runout_hub_clear_t = None
            if (raw is not None
                and self._runout_cleared is lane):
                self._runout_cleared = None
            return
        if (not drain
            and self._runout_cleared is lane):
            return
        now = self.reactor.monotonic()
        t0 = self._runout_hub_clear_t
        if t0 is None:
            self._runout_hub_clear_t = now
            return
        if now - t0 < self.HUB_CLEAR_S:
            return
        self._runout_hub_clear_t = None
        if drain:
            self._end_runout_drain(f"the hub sensor reads it gone (0x{raw:02X})")
            return
        self._runout_cleared = lane
        self.set_feed_assist(lane, False)
        if lane.name in self._tails:
            self.logger.info(f"{self.name}: {lane.name}'s tail has left the unit "
                             f"(0x{raw:02X}): stopped the follower, the extruder pulls "
                             f"the rest")
            return
        self.logger.info(f"{self.name}: {lane.name} ran out and its hub "
                         f"sensor reads clear (0x{raw:02X}): stopped the follower. "
                         f"AFC still records {lane.name} at the toolhead: unload it, "
                         f"or run UNSET_LANE_LOADED if the toolhead is empty too.")

    def _start_runout_drain(self, lane: Any) -> None:
        """
        Keep the follower pushing a lane that ran out, after its unload.

        :param lane: the lane that ran out and was just unloaded
        """
        self._runout_drain = lane
        self._runout_hub_clear_t = None

    def _end_runout_drain(self, why: str, drop: bool = True) -> None:
        """
        Stop pushing a lane that ran out (see _start_runout_drain).

        :param why: what ended it, for the log
        :param drop: send the assist-off; False when the caller takes the follower over itself
        """
        lane = self._runout_drain
        if lane is None:
            return
        self._runout_drain = None
        if drop:
            self.set_feed_assist(lane, False)
        routine_info(self.logger, f"{self.name}: stopped pushing {lane.name}'s "
                                  f"leftover: {why}")

    def check_runout(self, lane: Any = None) -> bool:
        """
        Whether a bay going empty is a runout AFC should act on.

        :param lane: the lane whose bay emptied
        :return bool: True if a runout should be acted on for this lane
        """
        if lane is None:
            return False
        return (self.afc.function.is_printing()
                and not self.afc.error_state
                and lane.tool_loaded
                and not lane.tail_pending
                and lane.extruder_obj.lane_loaded == lane.name)

    def _finishes_tail(self, lane: Any) -> bool:
        """
        Whether a lane that ran out prints its tail first, which takes `finish_tail_on_runout` and
        a way to tell when the tail is used up. Without `tail_size` that is the lane's own path
        length once it is known, set here for AFC to count. With a toolhead sensor the length only
        has to be long enough for the sensor to read empty first.

        :param lane: the lane that ran out
        :return bool: True when the print goes on with the tail
        """
        if not self.finish_tail_on_runout:
            return False
        if self._tail_from_path:
            path = self._tail_path(lane)
            if lane.tail_sensor_usable():
                self.tail_size = (path or self.afc_bowden_length) + TAIL_SHORT_MM + STAGE_MM[0]
            else:
                self.tail_size = 0.0 if path is None else max(path - TAIL_SHORT_MM, 0.0)
        return (self.tail_size > 0
                or lane.tail_sensor_usable())

    def _tail_path(self, lane: Any) -> Optional[float]:
        """
        How far it is from a lane's bay to its toolhead, as the last load to that toolhead measured
        it. The unit's own path length stands in when all of its lanes feed one extruder.

        :param lane: the lane that ran out
        :return float: the length in mm, or None when it is not known
        """
        measured = self._tail_paths.get(lane.extruder_obj.name)
        if measured is not None:
            return measured
        if (self.afc_bowden_length == DEFAULT_BOWDEN_MM
            or any(other.extruder_obj is not lane.extruder_obj for other in self.lanes.values())):
            return None
        return self.afc_bowden_length

    def _note_tail_path(self, lane: Any, measured: Optional[float], source: str) -> None:
        """
        Remember how far a finished load fed a lane, for the length of its tail.

        :param lane: the lane that was loaded
        :param measured: the path length the load measured in mm, or None
        :param source: what measured it
        """
        if (measured is None
            or source != "odometer"
            or self._load_retried):
            return
        if (self._is_bmcu()
            and not self._bmcu_from_home):
            # It began wherever the last unload left the tip.
            return
        self._tail_paths[lane.extruder_obj.name] = measured

    def lane_refilled(self, lane: Any) -> bool:
        """
        Whether a new spool already sits in the bay of a lane that ran out.

        :param lane: the lane that ran out
        :return bool: True when the bay holds a spool again
        """
        slot = self._slot_of(lane)
        return (lane.name in self._runout_empty
                and slot is not None
                and self._presence_ok
                and bool((self._slots[slot] or {}).get("present"))
                and self._inlet_ran_out_at(slot) is None)

    def _refilled_behind_tail(self, lane: Any) -> bool:
        """
        Whether a new spool sits, or may sit, in the bay of a lane whose tail is still in the path.
        Pushing it would send the new filament up behind the tail.

        :param lane: a lane AFC records at the toolhead
        :return bool: True when the bay must not be fed
        """
        return (lane.name in self._tails
                and not self._bay_ran_out(lane))

    def lane_unloading(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Have a tool change purge the whole of a tail that is printed short of its end, and a runout
        its last bit, which would keep the next lane from the extruder. Then set the lane's LEDs.

        :param lane: the lane that is unloaded
        :param gcmd: command context the LED macro is run through, if any
        """
        end = self._tails.get(lane.name)
        if (self._tail_from_path
            and lane.tail_pending
            and end is not None):
            lane.tail_end_pos = end + self._tail_purge_extra(lane)
            if (self.purge_tail
                and self.afc.poop):
                lane.skip_unload = False
        super().lane_unloading(lane, gcmd=gcmd)

    def _tail_purge_extra(self, lane: Any) -> float:
        """
        How much longer a tail may be than the length that is printed of it, which a purge of the
        whole tail adds.

        :param lane: the lane that ran out
        :return float: the length in mm
        """
        extra = TAIL_INLET_MM if lane.name in self._tail_inlet else 0.0
        if not lane.tail_sensor_usable():
            # A BMCU's path begins where it stages a spool, its tail at the lane's switch.
            extra += TAIL_SHORT_MM + (STAGE_MM[0] if self._is_bmcu() else 0)
        return extra

    def _tail_left_bay(self, slot: int) -> None:
        """
        Count a tail again from its bay's outlet switch, where the path length begins, once the
        spool's end passes it. The runout came from the inlet switch before it.

        :param slot: 0-based AMS slot index on this unit
        """
        lane = self._lane_for_slot(slot)
        if lane is None:
            return
        self._tail_refilled.discard(lane.name)
        start = self._tail_inlet.pop(lane.name, None)
        if (start is None
            or not self._tail_from_path
            or self._tails.get(lane.name) is None):
            return
        at = self.afc.function.get_extruder_pos(extruder=lane.extruder_obj.toolhead_extruder)
        if (at - start > TAIL_INLET_MM
            or not self._finishes_tail(lane)):
            # That far on it is another spool that left the bay. A purge still takes the most there
            # may be.
            self._tail_inlet[lane.name] = None
            return
        end = at + self.tail_size
        self._tails[lane.name] = end
        if lane.tail_pending:
            lane.tail_end_pos = end
            if lane.status == AFCLaneState.TOOL_UNLOADING:
                lane.tail_end_pos += self._tail_purge_extra(lane)
        self.logger.debug(f"{self.name}: {lane.name}'s tail left bay {slot + 1} {at - start:.0f}mm "
                          f"after its runout; {self.tail_size:.0f}mm of it to print from here")

    def _put_in_behind_tail(self, slot: int) -> bool:
        """
        Whether a new spool was just put in a bay that the last spool's end has not left yet. The
        bay reads full all along, so only its inlet switch tells.

        :param slot: 0-based AMS slot index on this unit
        :return bool: True once for each new spool
        """
        lane = self._lane_for_slot(slot)
        if (lane is None
            or self._tail_inlet.get(lane.name) is None):
            return False
        if self._inlet_ran_out_at(slot) is not None:
            self._tail_refilled.discard(lane.name)
            return False
        if lane.name in self._tail_refilled:
            return False
        self._tail_refilled.add(lane.name)
        return True

    def _check_tail_left(self, slot: int, info: dict) -> None:
        """
        Stop pushing a tail with a new spool behind it once the bay's hub sensor reads it gone, and
        count it again from there. Pushed until then, its end is not held in the feeder. A new spool
        pushed up right behind it keeps the sensor full, so the most it can be to there ends it too.

        :param slot: 0-based AMS slot index on this unit
        :param info: the bay's normalized slot record
        """
        lane = self._lane_for_slot(slot)
        if (lane is None
            or lane.name not in self._tail_refilled):
            return
        start = self._tail_inlet.get(lane.name)
        at = self.afc.function.get_extruder_pos(extruder=lane.extruder_obj.toolhead_extruder)
        if (self._hub_reads_filament(info) is not False
            and start is not None
            and at - start <= TAIL_INLET_MM):
            return
        self._tail_left_bay(slot)
        self.set_feed_assist(lane, False)
        self.logger.debug(f"{self.name}: stopped pushing {lane.name}'s tail, bay {slot + 1}'s hub "
                          f"sensor reads {info.get('hub_raw')}")

    def lane_tool_unloaded(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Forget the tail of a lane that left the toolhead, and the temperature of one whose bay is
        empty, then set its LEDs. A toolchanger calls this for a lane that is still loaded too,
        whose tail stays.

        :param lane: the lane that is unloaded
        :param gcmd: command context the LED macro is run through, if any
        """
        slot = self._slot_of(lane)
        if (not lane.tool_loaded
            and slot is not None
            and self._presence_ok
            and not self._prev_present[slot]):
            # Kept past the removal of its spool for this unload.
            lane.extruder_temp = None
        if (not lane.tool_loaded
            and lane.name in self._tails):
            del self._tails[lane.name]
            self._tail_inlet.pop(lane.name, None)
            self._tail_refilled.discard(lane.name)
            self._raise_over_print()
            for unit in self.afc.units.values():
                if isinstance(unit, afcBambuAMS):
                    unit._tail_ends.add(lane.extruder_obj.name)
        super().lane_tool_unloaded(lane, gcmd=gcmd)

    def _raise_over_print(self) -> None:
        """
        Raise the toolhead to where a tool change started from, since the kick after a purge leaves
        it low and the next move may cross the print.
        """
        afc = self.afc
        if not afc.position_saved:
            return
        height = afc.last_gcode_position[2] + afc.z_hop
        if afc.gcode_move.last_position[2] < height:
            afc.move_z_pos(height, "over the print", wait_moves=True)

    def lane_unloaded(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Have the tag of a spool that stays in its bay after an eject looked up in Spoolman again,
        since AFC takes the spool off the lane then, and set the lane's LEDs.

        :param lane: the lane that was ejected
        :param gcmd: command context the LED macro is run through, if any
        """
        if not lane.spool_id:
            self._spoolman_latched.discard(self._slot_of(lane))
        super().lane_unloaded(lane, gcmd=gcmd)

    def _check_tail(self, eventtime: float, gcmd: AFCGcmd) -> None:
        """
        Go on counting a tail that an earlier print left in the path, and end one whose toolhead
        sensor already reads empty. AFC itself acts only when that sensor changes.

        :param eventtime: reactor time
        :param gcmd: command context the runout runs through
        """
        for name in list(self._tails):
            left = self.lanes.get(name)
            if (left is None
                or not left.tool_loaded):
                del self._tails[name]
            elif (left.tail_pending
                  and left.status != AFCLaneState.TOOL_UNLOADING):
                # A new print drops the length of a tail its toolhead sensor still sees, without
                # which the tail can't be purged, and a purge that failed leaves a longer one.
                left.tail_end_pos = self._tails[name]
        if not self._tails:
            return
        lane = self.lanes.get(self.afc.current)
        if (lane is None
            or lane.name not in self._tails
            or lane.status == AFCLaneState.TOOL_UNLOADING
            or self.afc.in_toolchange
            or self.afc.error_state
            or not self.afc.function.is_printing()):
            self._tail_empty_at = None
            return
        if not lane.tail_pending:
            self._go_on_with_tail(lane, gcmd)
            return
        if (not lane.tail_sensor_usable()
            or lane.get_toolhead_pre_sensor_state()):
            self._tail_empty_at = None
            return
        # Counted in filament, as a pause for the sensor's own event takes a while to come.
        at = self.afc.function.get_extruder_pos(eventtime,
                                                extruder=lane.extruder_obj.toolhead_extruder)
        if self._tail_empty_at is None:
            self._tail_empty_at = at
        elif at - self._tail_empty_at >= TAIL_EMPTY_MM:
            self._tail_empty_at = None
            self.afc.reactor.register_callback(lambda _et: lane._end_tail(gcmd="callback"))

    def _go_on_with_tail(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Print the rest of a tail that was still in the path when the last print ended.

        :param lane: the lane whose tail it is
        :param gcmd: command context the runout runs through
        """
        end = self._tails[lane.name]
        size = self.tail_size
        if end is not None:
            used = self.afc.function.get_extruder_pos(extruder=lane.extruder_obj.toolhead_extruder)
            self.tail_size = max(end - used, 1.0)
        try:
            lane._start_runout(gcmd)
        finally:
            self.tail_size = size

    def handle_runout(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Bambu runout, before AFC's infinite spool or pause.

        :param lane: the lane that ran out
        :param gcmd: command context the LED macro and pause run through
        :return bool: True if handled here (paused), False to let AFC's infinite spool run
        """
        where = f"{self.name}"
        slot = self._slot_of(lane)
        if slot is not None:
            where += f" bay {slot + 1}"
        if self._finishes_tail(lane):
            self._runout_empty.add(lane.name)
            return False
        target_name = lane.runout_lane
        target = self.afc.lanes.get(target_name)
        if (target is not None
            and target.extruder_obj is not lane.extruder_obj):
            self._runout_empty.add(lane.name)
            self.logger.info(f"{self.name}: {lane.name} ran out, switching to "
                             f"its runout lane {target_name} on another extruder (the AMS "
                             f"retract is skipped)")
            return False
        if not target_name:
            why = f"{lane.name} has no runout lane set."
        elif target is None:
            why = f"its runout lane {target_name} was not found."
        else:
            why = (f"its runout lane {target_name} feeds the same extruder, "
                   f"and the leftover filament is in the way.")
        lane.status = AFCLaneState.NONE
        self._runout_empty.add(lane.name)
        self.lane_not_ready(lane, gcmd)
        self.afc.error.AFC_error(f"Runout on {lane.name} ({where}): the spool ran out, and the "
                                 f"leftover filament is past the AMS feeder, so it cannot be "
                                 f"pulled back. Paused without unloading, since {why}\n"
                                 f"The follower keeps pushing, so the leftover is not held in the "
                                 f"feeder: unload {lane.name} and pull the leftover out, load the "
                                 f"next spool, then resume.", pause=True, gcmd=gcmd)
        return True

    def _arm_presence_runout(self, slot: int, inlet: bool = False) -> None:
        """
        Start the confirm window for a bay that emptied under a printing lane.

        :param slot: 0-based AMS slot index on this unit
        :param inlet: True when armed by the inlet switch, not presence
        """
        lane = self._lane_for_slot(slot)
        if (lane is None
            or slot in self._runout_pending
            or not self.check_runout(lane)):
            return
        what = ("the AMS says its inlet switch cleared" if inlet else "went empty")
        self.logger.debug(f"{self.name}: AMS bay {slot + 1} {what} under {lane.name} while "
                          f"printing; runout if it stays empty for {self.RUNOUT_CONFIRM_S:.1f}s")
        self._confirm_runout_later(slot, self.reactor.monotonic())

    def _confirm_runout_later(self, slot: int, t0: float) -> None:
        """
        Look at a bay's runout again after RUNOUT_CONFIRM_S.

        :param slot: 0-based AMS slot index on this unit
        :param t0: when the bay emptied
        """
        self._runout_pending[slot] = t0
        reactor = self.afc.reactor
        reactor.register_callback(
            lambda _et: self._confirm_presence_runout(slot, t0, "callback"),
            reactor.monotonic() + self.RUNOUT_CONFIRM_S)

    def _confirm_presence_runout(self, slot: int, t0: float, gcmd: AFCGcmd) -> None:
        """
        Run the runout if the bay is still empty and the bus can say so.

        :param slot: 0-based AMS slot index on this unit
        :param t0: the arm time, so a stale callback cannot fire a newer arm
        :param gcmd: command context the runout runs through
        """
        if self._runout_pending.get(slot) != t0:
            return
        del self._runout_pending[slot]
        if ((self._slots[slot].get("present")
             and self._inlet_ran_out_at(slot) is None)
            or not self._scan_primed):
            return
        latest = self._bridge.latest_status() if self._bridge is not None else None
        if (not self._unit_online(latest)
            or not self._presence_known(latest)):
            self.logger.warning(f"{self.name}: AMS bay {slot + 1} read empty mid-print, but the "
                                f"BridgeBox cannot vouch for presence right now; not treating it "
                                f"as a runout")
            return
        lane = self._lane_for_slot(slot)
        if (lane is None
            or not self.check_runout(lane)):
            return
        if (self.afc.in_toolchange
            or self.afc.current_state in self._AFC_CHANGE_STATES):
            # AFC is still purging the lane in, or already takes it out.
            self._confirm_runout_later(slot, t0)
            return
        self.logger.info(f"{self.name}: RUNOUT on {lane.name}: AMS bay {slot + 1} stayed empty "
                         f"while printing")
        try:
            if not self.handle_runout(lane, gcmd):
                if self._finishes_tail(lane):
                    lane._start_runout(gcmd)
                    if lane.tail_pending:
                        self._tails[lane.name] = lane.tail_end_pos
                        self._tail_inlet.pop(lane.name, None)
                        self._tail_refilled.discard(lane.name)
                        if self._slots[slot].get("present"):
                            self._tail_inlet[lane.name] = lane.tail_last_pos
                else:
                    lane._perform_runout(gcmd)
        except Exception as e:
            self.logger.error(f"{self.name}: runout handling for {lane.name} failed: {e}",
                              traceback=traceback.format_exc())
            try:
                self.afc.error.AFC_error(f"Runout on {lane.name} (AMS bay {slot + 1}) could not "
                                         f"be handled: {e}", pause=True, gcmd=gcmd)
            except Exception:
                self.logger.debug(f"{self.name}: could not pause the print",
                                  traceback=traceback.format_exc())
        self.afc.save_vars()

    def _lane_for_slot(self, slot: int) -> Optional[Any]:
        """
        Return the lane mapped to ``slot`` on this unit, or None.

        :param slot: 0-based AMS slot index on this unit
        :return Optional[Any]: the mapped lane, or None if the slot is unmapped
        """
        return next((self.lanes[name] for name, bay in self._slot_map.items()
                     if (bay == slot
                         and name in self.lanes)), None)

    # One profile per model.
    _PROFILES = {
        "ams1": {
            "fw_model": 0,
            "commands_scan": True,
            "pre_read_safe": True,  # a plain 0x211 is this bay's own record
            "measure_route": "narration",  # narrates "odom C:..,P:NN%"
            "quiet_while_measuring": False,
            "slots": 4,
        },
        "ams2": {
            "fw_model": 1,
            "commands_scan": True,
            "pre_read_safe": True,
            "measure_route": "narration",
            # Applying the tag at "read success,valid" aborts an AMS 2's calibration.
            "quiet_while_measuring": True,
            "slots": 4,
        },
        "ht": {
            "fw_model": 2,
            "commands_scan": False,  # firmware-armed on the insert edge
            "pre_read_safe": False,  # a plain read serves the flash cache
            "measure_route": "narration",
            # The HT measures fine with the apply going out mid-cycle.
            "quiet_while_measuring": False,
            "slots": 1,
        },
        "lite": {
            "fw_model": None,
            "commands_scan": False,
            "pre_read_safe": True,
            "measure_route": None,
            "quiet_while_measuring": False,
            "slots": 4,
        },
    }

    @property
    def profile(self) -> dict:
        """
        This unit's model profile, the single source of model behavior.

        :return dict: the profile for this unit's ams_model, the AMS 2's while it is unknown
        """
        return self._PROFILES.get(self.ams_model, self._PROFILES["ams2"])

    def _send_unit_model(self, bridge: Any) -> None:
        """
        Tell the firmware which machine this unit is. An AMS Lite has no number there.

        :param bridge: the BambuBridge to send on
        """
        model = self.profile["fw_model"]
        if model is not None:
            bridge.send({"cmd": "model", "unit": self.ams_index, "m": model})

    def _is_ht(self) -> bool:
        """
        Whether this unit is an AMS HT.

        :return bool: True for an AMS HT
        """
        return self.ams_model in _HT_MODELS

    def _is_lite(self) -> bool:
        """
        Whether this unit is an AMS Lite.

        :return bool: True for an AMS Lite
        """
        return self.ams_model in _LITE_MODELS

    def _check_lite_config(self, config: Any) -> None:
        """
        Refuse an AMS Lite setup that cannot stop its feed or share its bus.

        :param config: this unit's config section
        :raises config.error: naming every problem found
        """
        fc = getattr(config, "fileconfig", None)
        if fc is None:
            return
        me = config.get_name()
        unit = me.split()[-1]

        def _opt(section: str, key: str) -> Optional[str]:
            """
            One option of another section, trimmed; None when unset or blank.

            :param section: the section name
            :param key: the option
            :return str: the value, or None
            """
            if (not fc.has_section(section)
                or not fc.has_option(section, key)):
                return None
            return (fc.get(section, key) or "").strip() or None

        problems: List[str] = []
        port = (self.serial_port or "").strip()
        for sec in fc.sections():
            m = re.match(r"(?i)afc_bambuams\s+(\S+)$", sec)
            if (port
                and m
                and sec != me
                and (_opt(sec, "serial_port") or "") == port):
                problems.append(f"[{sec}] is on the same BridgeBox ({port}). An AMS Lite is "
                                f"the only device on its bus; give it a BridgeBox of its own.")
        snapmaker = hasattr(self.printer, "get_snapmaker_config_dir")
        hubs: Dict[str, str] = {}
        exts: Dict[str, str] = {}
        for sec in fc.sections():
            m = re.match(r"(?i)afc_lane\s+(\S+)$", sec)
            if (not m
                or (_opt(sec, "unit") or "").split(":")[0] != unit):
                continue
            lane = m.group(1)
            hub = _opt(sec, "hub") or self.hub
            if hub:
                hubs[lane] = hub
            else:
                problems.append(f"{lane}: an AMS Lite has no hub. Set hub: direct on the "
                                f"lane, or name an [AFC_hub] with a switch_pin.")
            ext = _opt(sec, "extruder") or self.extruder
            if ext is None:
                continue
            exts[lane] = ext
            ext_sec = f"AFC_extruder {ext}"
            start = (_opt(ext_sec, "pin_tool_start") or "").lower()
            if start in ("virtual", "unknown"):
                problems.append(f"{lane}: [{ext_sec}] has pin_tool_start: {start}. An AMS "
                                f"Lite needs a real toolhead sensor or none: set "
                                f"pin_tool_start to the pin of a filament switch before "
                                f"the extruder gears, or remove it and the AMS Lite's "
                                f"odometer ends the load.")
            elif start == "buffer":
                if not (_opt(sec, "buffer")
                        or _opt(ext_sec, "buffer")
                        or self.buffer_name):
                    problems.append(f"{lane}: [{ext_sec}] has pin_tool_start: buffer, but "
                                    f"no buffer is set for this lane (buffer: on the "
                                    f"lane, the extruder or [{me}]). Without one an AMS "
                                    f"Lite has nothing to stop its feed.")
            elif (not start
                  and _opt(ext_sec, "u1_filament_sensor_name")
                  and not snapmaker):
                problems.append(f"{lane}: [{ext_sec}] uses u1_filament_sensor_name, the "
                                f"Snapmaker U1's own sensor, which counts only on a U1. "
                                f"Set pin_tool_start to a filament switch instead, or "
                                f"remove both and the AMS Lite's odometer ends the load.")
        for what, named, fix in (
                ("extruder", exts, "Put every lane on the same extruder."),
                ("hub", hubs, "Give every lane the same hub: direct, or the "
                              "[AFC_hub] at the splitter.")):
            if len(set(named.values())) > 1:
                pairs = ", ".join(f"{lane}: {name}"
                                  for lane, name in named.items())
                problems.append(f"mode: combined runs the trays through one splitter "
                                f"into one toolhead, but the lanes name more than one "
                                f"{what} ({pairs}). {fix}")
        if problems:
            error_str = (f"[{me}] ams_model: lite cannot run this setup:\n"
                         + "\n".join(problems))
            raise config.error(error_str)

    def _send_ht_flag(self, bridge: Any, persist: bool = True) -> None:
        """
        Tell the firmware whether this unit is an AMS HT, so it arms the RFID scan on the slot's
        insert edge (device 0x1800).

        :param bridge: the BambuBridge to send on
        :param persist: passed to _send_bindings; False leaves the binding table unsaved (a live
        change whose caller persists once)
        """
        is_ht = self._is_ht()
        uid = self.unit_uid or ""
        bridge.send({"cmd": "htunit", "unit": self.ams_index, "on": 1 if is_ht else 0})
        if (is_ht
            and self.ht_0f_hold):
            bridge.send({"cmd": "ht0fhold", "on": 1})
        # The firmware holds measure_on_insert, so it is re-sent at connect.
        bridge.send({"cmd": "capen", "unit": self.ams_index,
                     "on": 1 if self.measure_on_insert else 0})
        # And whether a lane is in a toolhead, which holds every insert scan on the chain.
        pathload = 1 if _lane_in_toolhead(self) is not None else 0
        self._pathload_sent = pathload
        bridge.send({"cmd": "pathload", "unit": self.ams_index, "on": pathload})
        # The firmware places HTs at 0x80-0x87 and boxed units at 0x00-0x03.
        if (is_ht
            and len(uid) == 24):
            bridge.send({"cmd": "htuid", "uid": uid})
        if self.bus_serial:
            bridge.send({"cmd": "serial", "s": self.bus_serial[:15]})
        self._send_bindings(bridge, persist=(persist
                                             and self._may_save_ids()))
        self._send_rc_span(bridge)

    def _may_save_ids(self) -> bool:
        """
        Whether the binding table may be saved to the bridge's flash now.

        :return bool: True when the caller may follow its binds with a save
        """
        return (self._master is None
                or not self._master.hold_id_save(self))

    def _send_bindings(self, bridge: Any, only_uid: Optional[str] = None,
                       persist: bool = True) -> bool:
        """
        Pin every configured unit's UID to a stable array index.

        :param bridge: the bridge to send on
        :param only_uid: send just this UID's bind, at its place in the same table (a live model
        change moves no other entry)
        :param persist: follow the binds with idsave
        :return bool: True when the table was sent with an idsave
        """
        units = []
        for name, unit in self.printer.lookup_objects("AFC_BambuAMS"):
            uid = unit.unit_uid or ""
            if (len(uid) == 24
                and unit.serial_port == self.serial_port):
                units.append((unit._is_ht(), unit._bind_rank, name, uid, unit.profile["fw_model"]))
        if not units:
            return False
        # The firmware does class placement.
        units.sort()  # boxed first, then ams_index (frozen at init), then name
        for i, (_, _, _, uid, model) in enumerate(units[:12]):
            if only_uid in (None, uid):
                # So the firmware restores the model from flash, not judging all as AMS 1. An
                # AMS Lite has no number and binds as an AMS 2.
                bridge.send({"cmd": "bind", "uid": uid, "idx": i,
                             "m": 1 if model is None else model})
        # The firmware compares before writing, so a matching record touches no flash.
        if persist:
            bridge.send({"cmd": "idsave"})
        return persist

    def _send_rc_span(self, bridge: Any) -> None:
        """
        Tell the firmware how much of the address space to roll-call.

        :param bridge: the bridge to send on
        """
        # Opt-in: the firmware defaults to all twelve ids.
        if (self.rollcall_span_boxed is None
            and self.rollcall_span_ht is None):
            return
        bridge.send({"cmd": "rcspan", "boxed": self.rollcall_span_boxed or 0,
                     "ht": self.rollcall_span_ht or 0})

    def _send_mc_addr(self, bridge: Any) -> None:
        """
        Point this unit's MC poll set at its own device and id.

        :param bridge: the bridge to send on
        """
        # As the firmware derives it (mc_id_for_index).
        pay = (self.mc_ams_id if self.mc_ams_id >= 0
               else (self.mc_id_base | mc_id_for_index(self.ams_index)))
        bridge.send({"cmd": "mcaddr", "unit": self.ams_index, "addr": self.mc_dev_addr,
                     "pay": pay})

    def _reconcile_empty_bays(self) -> None:
        """
        Clear any lane whose bay the unit reports empty, once at startup.
        """
        cleared = False
        for slot in range(self.unit_slots):
            if self._slots[slot].get("present"):
                continue
            lane = self._lane_for_slot(slot)
            if lane is None:
                continue
            if (lane.material
                or lane.spool_id not in (None, "", 0)):
                self.logger.debug(f"{self.name}: bay {slot + 1} is empty but {lane.name} still "
                                  f"held filament data -- clearing it")
                sid = lane.spool_id
                self._clear_lane_filament(lane)
                self._unbind_spool(lane)
                lane.td1_data, lane.need_purge = {}, False
                self._note_dropped_link(lane, sid, tagged=False)
                lane.send_lane_data()
                cleared = True
            # A different spool, or one since added to Spoolman, gets a fresh lookup.
            self._measure.forget_misses()
        if cleared:
            self.afc.save_vars()

    def _scan_in_flight(self, slot: int) -> bool:
        """
        Whether the unit is scanning a bay. Its spool turns until that is over, long after the tag
        was read.

        :param slot: 0-based AMS slot index
        :return bool: True until the scan is over
        """
        return (self._scan_cycle is not None
                and self._scan_cycle.slot == slot)

    _AFC_BUSY_STATES = ("Tool Loading", "Tool Unloading", "HUB Loading", "Ejecting", "Calibrating",
                        "Infinite Runout")

    def _afc_motion_busy(self) -> bool:
        """
        Is a load/unload in flight anywhere in AFC, any lane, any unit?

        :return bool: True while any lane is loading, unloading or ejecting
        """
        # Core AFC leaves in_toolchange set after a failed load outside a print.
        if (self.afc.in_toolchange
            and self._gcode_running()):
            return True
        # AFC stores the str enum, equal to its text.
        return any(lane.status in self._AFC_BUSY_STATES for lane in self.afc.lanes.values())

    def _gcode_running(self) -> bool:
        """
        Whether a G-code command is executing (the G-code mutex is held).

        :return bool: True while a command runs
        """
        return self.gcode.get_mutex().test()

    def _maybe_auto_scan(self, slot: int, present: bool, info: dict, gcmd: AFCGcmd) -> None:
        """
        Trigger an RFID/tag scan when a spool is newly inserted into a bay.

        :param slot: 0-based AMS slot index on this unit
        :param present: Whether the AMS currently reports a spool in the slot
        :param info: Normalized slot info (used to skip if already tagged)
        :param gcmd: command context a runout armed here runs through
        """
        # A 1-slot HT can report garbage bits for bays it lacks.
        if slot >= self.unit_slots:
            return
        if present:
            self._present_seen.add(slot)
            # A bay that fills again was not a runout.
            if self._inlet_ran_out_at(slot) is None:
                self._runout_pending.pop(slot, None)
            self._bmcu_free.discard(slot)
            if slot in self._bmcu_held:
                self._bmcu_held.discard(slot)
                self._bmcu_unstaged.add(slot)
        else:
            # The bridge says so once more for the next spool.
            self._insert_skipped.discard(slot)
            self._lite_fresh.discard(slot)
            self._bmcu_parked.pop(slot, None)
            self._bmcu_unsure.discard(slot)
            self._bmcu_out.pop(slot, None)
            gone = self._lane_for_slot(slot)
            if (slot in self._bmcu_unstaged
                or (gone is not None
                    and gone.tool_loaded)):
                self._bmcu_unstaged.discard(slot)
                self._bmcu_held.add(slot)
        if not self._hold_presence(slot, present, gcmd):
            self._presence_edge(slot, present, info, gcmd)

    def _hold_presence(self, slot: int, present: bool, gcmd: AFCGcmd) -> bool:
        """
        Whether a bay's presence has to wait before it is acted on. A load, an unload and the bay's
        own scan move filament past its switch, so a bay that reads empty then has lost its spool
        only once it read so for RUNOUT_CONFIRM_S, and is dealt with when the load or unload is
        over. When it holds a spool again by then, that is another one: the removal is acted on
        here, and the caller goes on with the insert.

        :param slot: 0-based AMS slot index on this unit
        :param present: Whether the AMS currently reports a spool in the slot
        :param gcmd: command context a runout armed here runs through
        :return bool: True while the bay's last known state stands
        """
        moving = self._load_in_progress or self._unload_in_progress
        held = moving or self._scan_in_flight(slot)
        empty = self._empty_in_move
        if not self._prev_present[slot]:
            empty.pop(slot, None)
        elif (not present
              and (held
                   or slot in empty)):
            now = self.reactor.monotonic()
            empty[slot] = (empty.get(slot, (now, now))[0], now)
        if slot not in empty:
            return held
        first, last = empty[slot]
        if last - first < self.RUNOUT_CONFIRM_S:
            if not present:
                return True
            # Only the switch moved.
            del empty[slot]
            return held
        if moving:
            return True
        del empty[slot]
        if present:
            self._presence_edge(slot, False, {}, gcmd)
        return False

    def _presence_edge(self, slot: int, present: bool, info: dict, gcmd: AFCGcmd) -> None:
        """
        Act on a bay that filled or emptied: an insert is scanned, a removal clears the lane, and a
        spool that ends in a print is a runout.

        :param slot: 0-based AMS slot index on this unit
        :param present: Whether the bay holds a spool
        :param info: Normalized slot info, {} for a removal found out later
        :param gcmd: command context the lane's defaults run through
        """
        was_present = self._prev_present[slot]
        self._prev_present[slot] = present
        # So a reboot never re-reads what AFC restored at prep.
        if not self._scan_primed:
            return
        if not present:
            if was_present:
                self._spool_taken_out(slot, info)
            self._scan_notag[slot] = False
            self._held_scans.pop(slot, None)
            if self._scan_in_flight(slot):
                # It goes on without its spool.
                self._scan_cycle.slot = None
            self._release_scan_hold(slot)
            return
        if (was_present
            and self._put_in_behind_tail(slot)):
            self._presence_edge(slot, False, {}, gcmd)
            self._presence_edge(slot, True, info, gcmd)
            return
        if was_present:
            # The AMS 2 still reads the bay present but said its inlet cleared.
            cleared = self._inlet_ran_out_at(slot)
            if (cleared is not None
                and self._inlet_runout_armed.get(slot) != cleared):
                self._arm_presence_runout(slot, inlet=True)
                if slot in self._runout_pending:
                    self._inlet_runout_armed[slot] = cleared
        else:
            self._spool_put_in(slot)
        # Defaults for an insert that could not be scanned, once past a flap.
        due = self._defaults_due.get(slot)
        if (due is not None
            and self.reactor.monotonic() >= due):
            del self._defaults_due[slot]
            held = slot in self._defaults_quiet
            self._defaults_quiet.discard(slot)
            self._defaults_until_read(slot, info, say=not held, blank_ok=True, gcmd=gcmd)
            if held:
                self.afc.save_vars()
        if slot in self._held_scans:
            self._start_held_scan(slot)
        elif not was_present:
            self._scan_new_spool(slot)

    def _spool_put_in(self, slot: int) -> None:
        """
        Get a bay ready for the spool that was just put into it.

        :param slot: 0-based AMS slot index on this unit
        """
        self.logger.debug(f"{self.name}: spool INSERTED in slot {slot} (AMS bay {slot + 1})")
        # Switch narration from before this spool is about the last one.
        self._inserted_at[slot] = self.reactor.monotonic()
        if self._is_lite():
            # It pulls a new spool's tip to its outlet, so the first load runs the path.
            self._lite_fresh.add(slot)
        if (slot not in self._bmcu_stage
            and pulls_home(self.fw_version, self.fw_model)):
            # Its BMCU did not know yet how far to stage it, so it may be no farther than its home.
            self._bmcu_out[slot] = 0.0
            self._bmcu_unsure.add(slot)
        # A follower left pushing this bay would feed the new spool on.
        if (self._runout_drain is not None
            and self._slot_of(self._runout_drain) == slot):
            self._end_runout_drain("a spool went into its bay")
        lane = self._lane_for_slot(slot)
        if (lane is not None
            and lane.tail_pending
            and lane.name not in self._tail_refilled):
            self.set_feed_assist(lane, False)
        self._take_staged_spool(slot)

    def _spool_taken_out(self, slot: int, info: dict) -> None:
        """
        Forget the spool that left a bay, and clear its lane.

        :param slot: 0-based AMS slot index on this unit
        :param info: the bay's record, {} for a removal found out later
        """
        self.logger.debug(f"{self.name}: spool REMOVED from slot {slot} (AMS bay {slot + 1})")
        lane = self._lane_for_slot(slot)
        if (lane is None
            or lane.name not in self._tail_refilled):
            # The spool's tail has passed the feeder's sensor.
            self._tail_left_bay(slot)
        self._arm_presence_runout(slot)
        self._return_staged_spool(slot)
        if slot in self._present_seen:
            self._removed_bays.add(slot)
            self._cleared_bays.add(slot)
            # Its stamp, for a bay that only read empty for a moment: this frame's, or the last pair
            # seen if the percent is already gone.
            stamp = self._meas_seen.get(slot)
            if (info.get("meas_seq")
                and info.get("meas_pct") is not None):
                stamp = (info["meas_seq"], info["meas_pct"])
            self._meas_departed.pop(slot, None)
            if stamp is not None:
                self._meas_departed[slot] = stamp
        self._meas_seen.pop(slot, None)
        self._meas_baselined.discard(slot)
        # Lookups, refusals and insert defaults waiting here were for the spool that left.
        self._lookup_retry.pop(slot, None)
        self._lookup_refused.pop(slot, None)
        self._defaults_due.pop(slot, None)
        self._defaults_quiet.discard(slot)
        self._restored_bays.discard(slot)
        # The next spool gets its own lookup, and one since added to Spoolman is found.
        self._spoolman_latched.discard(slot)
        self._match_only_bays.discard(slot)
        self._measure.forget_spool(slot)
        if lane is not None:
            # Even if Spoolman-bound: a binding to an empty bay blocks the next real tag.
            self._clear_lane_filament(lane)
            self._unbind_spool(lane)
            lane.td1_data, lane.need_purge = {}, False
        # Or a restart before the next save restores the departed spool.
        self.afc.save_vars()

    def _scan_new_spool(self, slot: int) -> None:
        """
        Have a spool that was just put in read and measured, or its lane put on defaults when
        nothing will read it.

        :param slot: 0-based AMS slot index on this unit
        """
        printing = self._print_running()
        if (self._is_bmcu()
            and (printing
                 or not self.auto_scan)):
            # Nothing on a BMCU will read the spool.
            self._defaults_due[slot] = self.reactor.monotonic() + self.DEFAULTS_SETTLE_S
            self._defaults_quiet.add(slot)
            return
        if printing:
            # Never move filament mid-print.
            self._defaults_due[slot] = self.reactor.monotonic() + self.DEFAULTS_SETTLE_S
            return
        if (not self.auto_scan
            or self._bridge is None):
            return
        # The scan feeds the new spool out of its bay, into the path of a lane another unit on this
        # chain has in a toolhead.
        name = self._bay_name(slot)
        busy = self._chain_lane_in_toolhead()
        if busy is not None:
            self._defaults_due[slot] = self.reactor.monotonic() + self.DEFAULTS_SETTLE_S
            self._defaults_quiet.add(slot)
            self.logger.info(f"{self.name}: {name} was not scanned or measured, because "
                             f"{busy.name} is in a toolhead on this chain and the scan would "
                             f"feed into its path. {name} is on lane defaults; run "
                             f"AFC_BAMBU_SCAN LANE={name} once {busy.name} is unloaded")
            return
        if self._is_ht():
            # It scans the spool by itself, whatever else goes on.
            self._start_tag_scan(slot, SCAN_INSERT)
            return
        loaded = self._scan_blocked_by(self._lane_for_slot(slot))
        if loaded is not None:
            self._put_scan_off(slot)
            routine_info(self.logger, f"{self.name}: {name} goes on lane defaults until its new "
                                      f"spool is read, because {loaded.name} is in a toolhead and "
                                      f"a scan would feed into its path. It is scanned by itself "
                                      f"once {loaded.name} is unloaded")
            # Pull the new spool in the way a real printer does.
            self._maybe_insert_pullin(slot)
            return
        self._held_scans[slot] = SCAN_INSERT
        waits_for = self._start_held_scan(slot)
        if waits_for is not None:
            routine_info(self.logger, f"{self.name}: {name} is scanned once {waits_for}")

    #: When the running insert pull-in is over at the latest; 0.0 when none runs.
    _pullin_until: float = 0.0

    def _maybe_insert_pullin(self, slot: int) -> None:
        """
        Motion-only pull-in of a bay inserted while a lane is loaded (idle only). It ends early
        when a load, an unload or a print starts.

        :param slot: 0-based AMS slot index that was just inserted
        """
        bridge = self._bridge
        if (not self.insert_pullin
            or bridge is None):
            return
        if self._is_ht():
            return
        own = self._lane_for_slot(slot)
        if (own is not None
            and own.name in self._tails):
            # It would be pushed up behind the tail.
            return
        # The loaded lane must keep its follower.
        if (self._print_running()
            or self._afc_motion_busy()):
            return
        loaded = [ln for ln in self.lanes.values() if bool(ln.tool_loaded)]
        if not loaded:
            return
        r = self.afc.reactor
        now = r.monotonic()
        # One sequence at a time, so a re-engage cannot land in the next prime.
        if now < self._pullin_until:
            return
        until = self._pullin_until = now + 6.8
        followed = self._following_lane
        # 1) drop the follower so the unit leaves state:4
        for ln in loaded:
            self.set_feed_assist(ln, False)

        # 2) prime the new bay to the hub at +1.5 s (a prime does nothing in state:4) and +3.5 s
        def _prime(_et: float) -> None:
            """
            Reactor callback: send the prime command for the slot.

            :param _et: reactor event time
            """
            if self._pullin_until != until:
                return
            if (self._follower_owned()
                or self._afc_motion_busy()
                or self._print_running()):
                # They need the path to the hub, and a print its follower.
                _reengage(_et)
                return
            bridge.send({"cmd": "prime", "unit": self.ams_index, "slot": slot})
        r.register_callback(_prime, now + 1.5)
        r.register_callback(_prime, now + 3.5)

        # 3) re-engage once the prime has settled
        def _reengage(_et: float) -> None:
            """
            Reactor callback: end the pull-in and give the lane that was followed its follower back.

            :param _et: reactor event time
            """
            if self._pullin_until != until:
                return
            self._pullin_until = 0.0
            if (followed is None
                or not followed.tool_loaded
                or self._follower_owned()
                or not self._may_follow(followed)):
                return
            try:
                self._engage_follower(followed, "callback")
            except Exception:
                self.logger.debug(f"{self.name}: could not switch the follower of "
                                  f"{followed.name} on again", traceback=traceback.format_exc())
        r.register_callback(_reengage, now + 6.0)

        routine_info(self.logger, f"{self.name}: slot {slot} inserted while a lane is loaded "
                                  f"and idle -- dropping the follower, priming the bay in "
                                  f"(motion only, no scan/measure), then re-engaging the loaded "
                                  f"lane. Scan deferred.")

    def _start_tag_scan(self, slot: int, kind: str) -> None:
        """
        Scan a bay. Its tag then decides what the lane holds, or that it goes on defaults, unless
        the scan is only for the measurement.

        :param slot: 0-based AMS slot index on this unit
        :param kind: why the bay is scanned, one of the SCAN_ kinds
        """
        if kind in (SCAN_INSERT, SCAN_LATE):
            # A genuine insert reads the tag even over existing material.
            lane = self._lane_for_slot(slot)
            if (lane is not None
                and lane.spool_id in (None, "", 0)):
                self._clear_lane_filament(lane)
        if kind not in (SCAN_MEASURE, SCAN_AGAIN):
            self._defaults_due.pop(slot, None)
            self._defaults_quiet.discard(slot)
            self._open_scan(slot)
        self._send_scan(slot, kind)

    def _put_scan_off(self, slot: int) -> None:
        """
        Hold a new spool's scan until nothing is in its way, with the lane on defaults until then.

        :param slot: 0-based AMS slot index on this unit
        """
        self.logger.debug(f"{self.name}: the scan of {self._bay_name(slot)} waits until the "
                          f"chain is free and no print runs")
        self._release_scan_hold(slot)
        self._held_scans[slot] = SCAN_LATE
        self._defaults_due[slot] = self.reactor.monotonic() + self.DEFAULTS_SETTLE_S
        self._defaults_quiet.add(slot)

    def _clear_lane_filament(self, lane: Any) -> None:
        """
        Blank a lane's filament profile so a previous spool's data doesn't linger in the UI until a
        fresh tag reads or defaults are applied. A lane in the toolhead keeps its nozzle
        temperature, since what is still in there is unloaded at it.

        :param lane: The AFC lane object
        """
        blank: List[Tuple[str, Any]] = [
            ("material", ""), ("color", ""), ("multi_color", []), ("color_mode", ""), ("weight", 0),
            ("filament_name", ""), ("sub_type", ""), ("spool_vendor", ""), ("filament_id", ""),
            ("bed_temp", None)]
        if not lane.tool_loaded:
            blank.append(("extruder_temp", None))
        for attr, val in blank:
            setattr(lane, attr, val)
        # The tare came from the departed spool too.
        self._restore_config_tare(lane)

    def _finalize_scan(self, slot: int, scanned: bool = True, no_record: bool = False, *,
                       gcmd: AFCGcmd) -> None:
        """
        The no-tag outcome: give the lane its AFC defaults.

        :param slot: 0-based AMS slot index on this unit
        :param scanned: Whether a read was actually attempted
        :param no_record: True at startup when the bay is occupied and the lane, saved record and
        unit tag are all empty, so defaults are applied even without a scan
        :param gcmd: command context the spool assignment is run through
        """
        info = self._slots[slot]
        if not info.get("present"):
            self._return_staged_spool(slot)
            self._release_scan_hold(slot)
            return
        # A link or material on the lane describes the previous spool.
        lane = self._lane_for_slot(slot)
        if lane is None:
            self._release_scan_hold(slot)
            return
        # Without a scan a caller cannot tell an empty lane from a pending Spoolman fetch, except
        # with no_record=True, where lane, saved record and tag are all empty.
        if (not scanned
            and not no_record):
            self._release_scan_hold(slot)
            return
        # The status loop may have re-armed it.
        if scanned:
            # A failed read says nothing about the filament, so a measured weight is kept.
            held = self._held_measurements().get(slot)
            weight = lane.weight if held is not None else None
            self._clear_lane_filament(lane)
            if weight:
                lane.weight = weight
                self.logger.debug(f"{self.name}: {lane.name} -- kept the measured {weight} g "
                                  f"through a no-tag scan ({held}% held, no removal since)")
            self._unbind_spool(lane, "the scan read no tag, so this link is the previous spool's")
        try:
            self._apply_lane_defaults(lane, info)
            if self._give_staged_spool(lane, slot, gcmd):
                return
            # The chip UID usually reads when the profile does not.
            uid = info.get("rfid_uid")
            if uid:
                why = (f"the tag's UID is {str(uid).upper()}, bind it to a spool in Spoolman to "
                       f"track this reel")
                self._bind_by_uid_bg(lane, slot, str(uid), " on a read-less scan")
            elif (self._bridge is not None
                  and self._bridge.rfid_foreign_tag_since(self._scan_t0[slot],
                                                          addr=self.dry_dev_addr)):
                # It narrates a chip it cannot authenticate.
                why = ("the bay HAS a tag, but its keys are not Bambu's so the unit could not "
                       "read the profile (auth failed). A third-party spool: set the material on "
                       "the lane, or bind it in Spoolman by hand")
            elif scanned:
                why = ("the unit read no tag here. That is an empty bay, or a chip whose keys "
                       "are not Bambu's: an AMS reports a UID only for tags it can "
                       "authenticate, so no UID does not mean no chip")
            else:
                why = (f"nothing has read this bay yet. No scan was attempted, so this says "
                       f"nothing about the reader or the spool; reseat it, or run "
                       f"AFC_BAMBU_SCAN LANE={lane.name}")
            what = "no readable tag profile in" if scanned else "no tag on record for"
            routine_info(self.logger, f"{self.name}: {what} slot {slot}; applied lane defaults to "
                                      f"{lane.name} -- {why}")
            # Saved on the boot path, defaults would replace a record still in flight.
            if scanned:
                self.afc.save_vars()
        except Exception as e:
            self._log_fault(f"giving {lane.name} its defaults", e)

    def _take_staged_spool(self, slot: int) -> None:
        """
        Keep the spool set for the next load (SET_NEXT_SPOOL_ID, a spool scanner) for the spool
        just put into this bay, until the bay is read.

        :param slot: 0-based AMS slot index the spool went into
        """
        afc = self.afc
        spool = afc.spool
        spool_id = spool.next_spool_id
        if (spool_id is None
            or afc.spoolman is None):
            return
        lane = self._lane_for_slot(slot)
        if lane is None:
            return
        spool.next_spool_id = None
        self._staged_spool[slot] = spool_id
        self.logger.debug(f"{self.name}: {lane.name} gets spool #{spool_id}, set for the next "
                          f"load, once its bay is read")

    def _give_staged_spool(self, lane: Any, slot: int, gcmd: AFCGcmd) -> bool:
        """
        Link a lane to the spool kept for its bay's insert, in place of its tag's spool or none.

        :param lane: the lane mapped to the bay
        :param slot: 0-based AMS slot index
        :param gcmd: command context the spool assignment is run through
        :return bool: True when a kept spool was linked
        """
        spool_id = self._staged_spool.pop(slot, None)
        if spool_id is None:
            return False
        self.afc.spool.set_spoolID(lane, spool_id, on_done=self.afc.save_vars, gcmd=gcmd)
        self.logger.info(f"{self.name}: {lane.name} is spool #{spool_id}, set for the next load")
        return True

    def _return_staged_spool(self, slot: int) -> None:
        """
        Set the spool kept for a bay for the next load again, when its spool came out unread.

        :param slot: 0-based AMS slot index
        """
        spool_id = self._staged_spool.pop(slot, None)
        spool = self.afc.spool
        if (spool_id is None
            or spool.next_spool_id is not None):
            return
        spool.next_spool_id = spool_id
        self.logger.info(f"{self.name}: the spool came out of slot {slot} before it was read, "
                         f"so spool #{spool_id} is set for the next load again")

    def _apply_lane_defaults(self, lane: Any, info: dict) -> None:
        """
        Give a lane AFC's defaults, and nothing from the bay's record.

        :param lane: the lane to fill
        :param info: the bay's normalized record
        """
        afc = self.afc
        info = {k: v for k, v in (info or {}).items()
                if k not in ("material", "sku", "variant_id", "color", "color_hex",
                             "temp_min", "temp_max", "weight",
                             "extruder_temp", "bed_temp")}
        apply_filament_defaults(
            lane, info,
            afc_defaults={
                "default_material_type": afc.default_material_type,
                "default_color": getattr(afc, "default_color", None),
            })

    def calibrate_bowden(self, cur_lane: Any, dis: float, tol: float,
                         gcmd: AFCGcmd) -> "Tuple[bool, str, int]":
        """
        Bowden calibration is not necessary on a Bambu AMS.

        :param cur_lane: lane the calibration was requested for; unused
        :param dis: distance the caller would have fed; unused
        :param tol: tolerance the caller would have applied; unused
        :param gcmd: the calibration command; unused
        :return tuple: (True, message, 0)
        """
        # CALIBRATE_AFC's BOWDEN path ignores calibration_lane_message().
        self.gcode.respond_info("Bambu AMS measures its own lane automatically -- bowden "
                                "calibration is not necessary.")
        return (True, "calibration_lane", 0)

    def calibrate_lane(self, cur_lane: Any, tol: float,
                       gcmd: AFCGcmd) -> "Tuple[bool, str, int]":
        """
        Lane calibration is automatic on a Bambu AMS, as with bowden.

        :param cur_lane: lane the calibration was requested for; unused
        :param tol: tolerance the caller would have applied; unused
        :param gcmd: the calibration command; unused
        :return tuple: (True, message, 0)
        """
        return (True, "calibration_lane", 0)

    def calibrate_hub(self, cur_lane: Any, tol: float, gcmd: AFCGcmd) -> "Tuple[bool, str, int]":
        """
        Hub calibration is not needed on a Bambu AMS.

        :param cur_lane: lane the calibration was requested for; unused
        :param tol: tolerance the caller would have applied; unused
        :param gcmd: the calibration command; unused
        :return tuple: (True, message, 0)
        """
        msg = ("Bambu AMS has no physical hub (internal multiplexing) -- "
               "hub calibration is not needed.")
        self.gcode.respond_info(msg)
        return (True, msg, 0)

    def calibration_lane_message(self) -> str:
        """
        The completion-prompt text for a Bambu AMS bowden/lane calibration.

        :return str: the prompt text, with a {lanes} placeholder
        """
        return ("\nBambu AMS measures its own lane automatically -- bowden/lane "
                "calibration is not necessary for: {lanes}\n")

    def _log_tag_readout(self, lane: Any, info: dict, force: bool = False) -> None:
        """
        Print what the tag actually said, on the read.

        :param lane: the AFC lane the tag was applied to
        :param info: normalized bridge slot info
        :param force: log even when the readout matches the last one printed
        """
        mat = info.get("material")
        if not mat:
            return
        # Once per distinct answer.
        slot, uid = info["index"], info.get("rfid_uid") or ""
        key = (uid, mat, info.get("meas_seq"))
        if (not force
            and self._readout_last.get(slot) == key):
            return
        self._readout_last[slot] = key
        color = info.get("color")
        meas = info.get("meas_pct")
        nominal = info.get("weight") or 1000
        if not meas:
            # The tag's remain field is no quantity: a sealed 1 kg spool ships with 0.8 in it.
            left = "no measurement yet"
        elif (slot in self._meas_baselined
              and self._meas_seen.get(slot, (None, None))[1] == meas
              and self._held_measurements().get(slot) != meas):
            # A stamp found at connect is not this session's measurement.
            left = f"{meas}% stamped before this connection, not applied"
        else:
            # Same grams the lane gets.
            pct = self._measure._remain_floor_pct(uid, meas)
            held = f", held at {pct}%" if pct != meas else ""
            full = " -- a full reel reads proud of the reference radius" if pct > 100 else ""
            left = (f"{meas}% MEASURED{held} "
                    f"(~{self._measure._grams_for(slot, lane, pct, nominal)} g{full})")
        # _say_spool_summary is the operator's line.
        self.logger.debug(
            f"{self.name}: {lane.name} tag -- {mat}"
            f"{' ' + str(info['sku']) if info.get('sku') else ''}"
            f" | color {'#' + color.lstrip('#') if color else '?'}"
            f" | uid {uid.upper() or '?'}"
            f" | remaining {left}"
            f" | nominal {nominal} g"
            f" | nozzle {info.get('temp_min') or '?'}"
            f"-{info.get('temp_max') or '?'}C"
            # Most Bambu tags leave it blank, and the figure is then the material table's.
            f" | bed {info.get('bed_temp') or '?'}C"
            f" ({info.get('bed_temp_source') or 'unknown'})")

    def _boot_hold(self, lane: Any, info: dict) -> bool:
        """
        Whether this bay's cached record must not be written onto its lane yet.

        :param lane: The AFC lane object
        :param info: Normalized slot info for this bay
        :return bool: True to leave the lane alone
        """
        slot = info.get("index")
        if slot in self._scanned_bays:
            return False
        # A bay whose removal cleared the lane in this process holds nothing AFC restored.
        if slot in self._cleared_bays:
            return False
        # Nor do defaults this connection applied: a tag after them is a read.
        if slot in self._defaulted_bays:
            return False
        return (lane.spool_id not in (None, "", 0)
                or lane.material not in (None, ""))

    def _unbound_lookup_state(self, lane: Any, info: dict) -> str:
        """
        Where a restored lane with no spool stands with its bay's one lookup.

        :param lane: the lane mapped to this bay
        :param info: the bay's normalized slot record
        :return str: "due": ask now; "wait": it will be asked once the bay is quiet; "stale": the
        record does not describe the lane; "no": nothing to ask for this bay
        """
        if (self.pool
            or lane is None
            or not info):
            return "no"
        slot = info.get("index")
        uid = info.get("rfid_uid")
        if (not info.get("present")
            or not uid
            or slot is None):
            return "no"
        if lane.spool_id not in (None, "", 0):
            return "no"
        if slot in self._spoolman_latched:
            return "no"
        lane_mat = str(lane.material or "").strip().lower()
        # A lane on defaults has nothing to test a record against.
        if (not lane_mat
            or not (_color_key(lane.color)
                    or lane.sub_type)):
            return "no"
        if self._uid_claimed_elsewhere(uid):
            return "stale"
        busy = (info.get("reread_pending")
                or self._scan_t0[slot] is not None
                or self._scan_in_flight(slot))
        tag = info.get("material")
        if (not tag
            or str(tag).lower() == "unknown"):
            return "wait" if busy else "no"
        material, _sub = _split_bambu_material(tag)
        if (material.strip().lower() != lane_mat
            or not _lane_color_is_records(lane, info)):
            return "stale"
        if busy:
            return "wait"
        due = self._lookup_retry.get(slot)
        if (due is not None
            and self.reactor.monotonic() < due):
            return "wait"
        return "due"

    def _lookup_unbound(self, lane: Any, info: dict, gcmd: AFCGcmd) -> None:
        """
        Ask Spoolman, once, for the spool carrying a restored lane's tag.

        :param lane: the lane mapped to this bay
        :param info: the bay's normalized slot record
        :param gcmd: command context the Spoolman bind runs through
        """
        if self._unbound_lookup_state(lane, info) != "due":
            return
        # This builds the delegate.
        if self._spool is None:
            return
        slot = info.get("index")
        latch = self._spoolman_latched
        latch.add(slot)
        self._lookup_retry.pop(slot, None)
        self.logger.debug(f"{self.name}: {lane.name} has no Spoolman spool and "
                          f"its bay's tag {str(info.get('rfid_uid')).upper()} "
                          f"({info.get('material')}) matches the lane -- looking the "
                          f"tag up in Spoolman; the lane is left as AFC restored it")
        self._spoolman_sync(lane, info, restored=True, gcmd=gcmd)

    def _lookup_coming(self, slot: Optional[int], info: dict) -> bool:
        """
        Whether _lookup_unbound will still send this bay its lookup.

        :param slot: 0-based AMS slot index
        :param info: that bay's normalized slot record
        :return bool: True while a lookup for this bay is still to be sent
        """
        if (slot is None
            or not info):
            return False
        afc = self.afc
        if (afc is None
            or afc.spoolman is None):
            return False
        lane = self._lane_for_slot(slot)
        return self._unbound_lookup_state(lane, info) in ("due", "wait")

    def _defaults_until_read(self, slot: int, info: dict, say: bool = True,
                             blank_ok: bool = False, *, gcmd: AFCGcmd) -> None:
        """
        A spool put into a bay during a print: lane defaults until it is read.

        :param slot: 0-based AMS slot index on this unit
        :param info: the bay's normalized slot record
        :param say: log the line telling the operator how to have it read (False when putting a lane
        back on defaults it was already given)
        :param blank_ok: a lane with no material and no spool also counts as cleared, for an insert
        edge into a bay that has been empty since before this connection (nothing on the lane to
        lose)
        :param gcmd: command context the spool assignment is run through
        """
        if slot not in self._removed_bays:
            if not blank_ok:
                return
            _bl = self._lane_for_slot(slot)
            if (_bl is None
                or _bl.material
                or _bl.spool_id not in (None, "", 0)):
                return
        named = info.get("rfid_uid") or info.get("material")
        if (named
            and not info.get("reread_pending")):
            return
        lane = self._lane_for_slot(slot)
        if lane is None:
            return
        if lane.spool_id not in (None, "", 0):
            self._clear_lane_filament(lane)
            self._unbind_spool(lane, "nothing has read the spool in the bay, so this "
                                     "link is the previous spool's")
        self._apply_lane_defaults(lane, info)
        # A held scan links it when it reads the bay.
        if (slot not in self._held_scans
            and self._give_staged_spool(lane, slot, gcmd)):
            return
        if not say:
            return
        routine_info(self.logger, f"{self.name}: spool INSERTED in slot {slot} during "
                                  f"a print, and nothing has read it -- {lane.name} is on lane "
                                  f"defaults and linked to no spool until it is read. The unit "
                                  f"may read it on its own; to read it yourself, run "
                                  f"AFC_BAMBU_SCAN LANE={lane.name} once the print is done")
        self.afc.save_vars()

    def _surface_slot_info(self, lane: Any, info: dict, gcmd: AFCGcmd) -> None:
        """
        Apply the AMS tag's profile to a lane: material, variant, color and print temps.

        :param lane: The AFC lane object
        :param info: Normalized slot info from bridge_slot_to_info
        :param gcmd: command context the lane's Spoolman bind runs through
        """
        tag_material = info.get("material")
        if (tag_material
            and tag_material.lower() == "unknown"):
            tag_material = None

        # An empty bay's record is the departed spool's, and a re-read owed is not current yet.
        if (("present" in info
             and not info.get("present"))
            or info.get("reread_pending")):
            if info.get("present"):
                self._apply_remain_weight(lane, info["index"])
            return

        # The AMS re-reports its cached record every frame, so until a bay is scanned on this
        # connection it may only fill a blank lane.
        self._settle_restored_bay(lane, info)
        if self._boot_hold(lane, info):
            # A restored lane with no spool still has its tag looked up.
            self._lookup_unbound(lane, info, gcmd)
            self._apply_remain_weight(lane, info["index"])
            return

        # The tag is the bay.
        if tag_material:
            # The tag overwrites any AFC default.
            color = info.get("color")
            color_hex = f"#{color}" if color else None
            nozzle_temp = tag_nozzle_temp(info)
            material, sub_type = _split_bambu_material(tag_material)
            # A linked spool's temperatures come from Spoolman, which holds one value, not a range.
            linked = (lane.spool_id not in (None, "", 0)
                      and not _materials_differ(lane.material, material))
            changed = (lane.material != material
                       or lane.sub_type != sub_type
                       or (color_hex
                           and lane.color != color_hex))
            lane.material = material
            # So every surface that shows a spool has them.
            lane.sub_type = sub_type
            lane.spool_vendor = BAMBU_BRAND
            # Same builder as ACE 2, so both render "Bambu PLA Matte".
            lane.filament_name = build_filament_name(BAMBU_BRAND, material, sub_type)
            if color_hex:
                lane.color = color_hex
            # The AMS reports a multi-color spool's first color only; Bambu's list has the rest.
            entry = bambu_multi_color(info)
            if (entry
                and entry[1]
                and not lane.multi_color):
                lane.multi_color = list(entry[1])
                lane.color_mode = "coaxial" if entry[0] == "coaxial" else "gradient"
                changed = True
            if (nozzle_temp is not None
                and not (linked
                         and lane.extruder_temp)):
                lane.extruder_temp = float(nozzle_temp)
            # Most tags leave bed temp blank.
            bed = info.get("bed_temp")
            if (bed is not None
                and ((info.get("bed_temp_source") == "tag"
                      and not linked)
                     or lane.bed_temp is None)):
                lane.bed_temp = float(bed)
            # A 0 g spool renders as empty, so an unset weight starts at the nominal one: the tag's
            # remain is not a measurement. Extrusion and restores own the weight once it is set.
            nominal = info.get("weight") or 1000
            if (not lane.weight
                or int(lane.weight) == nominal):
                lane.weight = nominal
            if changed:
                routine_info(self.logger,
                             f"{self.name}: applied tag to {lane.name}: "
                             f"{lane.filament_name or tag_material} "
                             f"{color_hex or ''}".rstrip())
                # Change-only.
                self.afc.save_vars()
                # A fill with no scan window (verdict "none") logs the tag that changed the lane.
                self._log_tag_readout(lane, info)
            # Match-only for a bay whose held record had a link (_note_dropped_link).
            slot_i = info.get("index")
            latch = self._spoolman_latched
            if slot_i not in latch:
                latch.add(slot_i)
                if not self._give_staged_spool(lane, slot_i, gcmd):
                    if slot_i in self._match_only_bays:
                        self._spoolman_sync(lane, info, restored=True, gcmd=gcmd)
                    else:
                        self._spoolman_sync(lane, info, gcmd=gcmd)
        # No readable tag yet: a default would show the wrong material and lock out the tag.
        elif info.get("rfid_uid"):
            # Only once the unit has answered, since a bay's UID outlives its cleared profile.
            slot_i = info.get("index")
            latch = self._spoolman_latched
            if slot_i not in latch:
                latch.add(slot_i)
                if not self._give_staged_spool(lane, slot_i, gcmd):
                    self._spoolman_sync(lane, info, gcmd=gcmd)

        # Nothing else touches the weight.
        self._apply_remain_weight(lane, info["index"])

    def _record_fresh(self, rec: dict) -> bool:
        """
        Whether a chamber record is recent enough to trust.

        :param rec: a record from _chamber_record()
        :return bool: True while it is under 120s old
        """
        return self.reactor.monotonic() - rec["seen"] < 120.0

    def _chamber_record(self) -> Optional[dict]:
        """
        This unit's own chamber telemetry, by CHAIN INDEX.

        :return dict: {"temp", "target", "state", "seen"} for this unit, or None when it has not
        narrated chamber telemetry
        """
        # An unclaimed spare or an unresolved UID sits at an index that is another unit's.
        if (self.pool
            or self._bridge is None
            or (self.unit_uid
                and not self._id_resolved)):
            return None
        return self._bridge._chmb_by_unit.get(self.ams_index)

    def _chamber_live(self) -> tuple:
        """
        Resolve this unit's chamber telemetry: is it live, can we attribute it, and when was it last
        seen.

        :return tuple: (live, attributable, seen_time)
        """
        rec = self._chamber_record()
        if rec is None:
            return False, False, 0.0
        return self._record_fresh(rec), True, rec["seen"]

    def _drop_silent_dry(self, refused_now: Any, started: Any) -> None:
        """
        Clear a dry cycle the unit silently ignored.

        :param refused_now: The unit's refusal on record for this attempt, if any
        :param started: When this cycle was commanded (reactor clock), or None
        """
        # An HT narrates no chamber lines while it heats, so its running countdown is its answer.
        if (not self._drying
            or refused_now
            or self.ams_model not in _HT_MODELS
            or started is None
            or self._dry_seen_live
            or self._dryrem_ticked_at > started
            or (self.reactor.monotonic() - started) <= DRY_SILENT_GRACE):
            return
        self._drying = False
        self._dry_host_refusal = (f"{self.name} never started the cycle -- the dry command drew no "
                                  f"reply and no chamber telemetry followed. An AMS HT that is "
                                  f"mid-task (scanning or feeding) ignores the command silently; "
                                  f"let it finish and start again.")
        self.logger.info(f"{self.name}: not drying -- the unit never answered "
                         f"the dry command (silent for {int(DRY_SILENT_GRACE)}s)")

    def _finish_timed_dry(self, started: Any, minutes: int, live: bool) -> None:
        """
        Clear a commanded dry cycle whose time has run out.

        :param started: When this cycle was commanded (reactor clock), or None
        :param minutes: The commanded length in minutes, 0 when unknown
        :param live: Whether chamber telemetry is fresh for this cycle
        """
        if (not self._drying
            or started is None
            or not minutes
            or live
            or (self.reactor.monotonic() - started) <= minutes * 60 + DRY_FINISH_GRACE):
            return
        self._forget_dry()
        self.logger.info(f"{self.name}: drying finished (the {minutes} min cycle "
                         f"ran out)")

    def _follow_arm_acked(self, latest: Optional[dict]) -> Optional[bool]:
        """
        Whether the bridge has seen this unit acknowledge its follower arm.

        :param latest: The most recent bridge status frame, or None
        :return Optional[bool]: whether it did, or None without a frame
        """
        if not latest:
            return None
        return bool(latest["armack"] & (1 << self.ams_index))

    def _track_dry_countdown(self, obj: dict) -> None:
        """
        Follow the unit's own dry countdown. One that runs down is a dry, also when this host did
        not start it, and a dry known only by its countdown ends with it.

        :param obj: A decoded bridge status event
        """
        left = (self._unit_entry(obj) or {}).get("dryrem", -1)
        if left < 0:  # firmware's unknown sentinel
            return
        now = self.reactor.monotonic()
        if left != self._dryrem_last:
            self._dryrem_last = left
            began, end = self._dryrem_run
            # A unit at rest says 0, but a damaged reply leaves a stray number until the next one.
            if abs(now + left - end) > DRYREM_END_SLACK_S:
                self._dryrem_run = (left, now + left)
            elif 0 < left < began:
                self._dryrem_ticked_at = now
                self._adopt_counted_dry(began, left)
        elif (self._drying
              and self._dry_started_at is None
              and now > self._dryrem_run[1] + DRY_FINISH_GRACE
              and not self._chamber_live()[0]):
            self._forget_dry()
            self.logger.info(f"{self.name}: drying finished (its countdown ran out)")

    def _adopt_counted_dry(self, was: int, left: int) -> None:
        """
        Take a countdown that has run long enough for a dry this host did not start, such as one
        from before a Klipper restart.

        :param was: the seconds it began with
        :param left: the seconds it has left
        """
        if (self._drying
            or was - left < DRYREM_RUN_S
            or self.reactor.monotonic() < self._dry_adopt_after):
            return
        self._drying = True
        # The unit is drying after all, so an earlier "never answered" no longer holds.
        self._dry_host_refusal = ""
        # So a load refused for drying can be traced.
        routine_info(self.logger, f"{self.name}: adopting the unit's own dry cycle -- "
                                  f"its countdown moved {was}s -> {left}s, so a cycle this "
                                  f"host did not start is running ({left}s left)")

    def _bridge_identity(self) -> dict:
        """
        Which bridge this unit is on and what it runs, for a panel and the AMS updater.

        :return dict: bridge_fw, bridge_wifi (whether its firmware has WiFi), bridge_link (how the
        host reaches it now: wifi or usb, None while no port is open), bridge_chip (the chip the
        bridge says it is, such as ESP32S3, so a firmware image can be picked for it) and
        bridge_port, which on serial_port: auto is the board the chain found, once it has found one
        """
        bridge = self._port_bridge()
        fw = wifi = chip = link = None
        if bridge is not None:
            fw = bridge.chain_diag()[1] or None
            link = bridge.link()
            info = bridge._info
            if info:
                wifi = info.get("link") == "wifi"
                chip = bridge.chip()
        port = self.serial_port or None
        finder = _bridge_mod._AUTO_FINDERS.get(port)
        if finder is not None:
            # False: a status read never opens a port to look for one.
            port = finder(False) or port
        return {"bridge_fw": fw, "bridge_wifi": wifi, "bridge_link": link, "bridge_chip": chip,
                "bridge_port": port}

    def get_status(self, eventtime: Any = None) -> dict:
        """
        Extend the base unit status with the bridge's slot view.

        :param eventtime: Klipper eventtime, forwarded to super().get_status
        :return dict: unit status including bridge online flag and slots
        """
        status = super().get_status(eventtime)
        # A bay without an AMS has no place in the chain: at its index 0 it would publish the first
        # real unit's state.
        bridge = None if self.pool else self._bridge
        latest = bridge.latest_status() if bridge is not None else None
        status["bridge_online"] = self._unit_online(latest)
        # bridge_online goes stale, not false.
        board = self._port_bridge()
        status["bridge_connected"] = board.is_connected() if board is not None else False
        down = board.down_since() if board is not None else None
        status["bridge_down_for"] = round(time.monotonic() - down, 1) if down is not None else None
        status["bridge_held"] = board.held() if board is not None else False
        status["ams_index"] = self.ams_index
        # op-04 byte[19]: 04 healthy, 07 stalled, None unreported.
        status["unit_state"] = self._unit_state(latest)
        humidity, temperature = unit_env(latest, self.ams_index)
        status["humidity"] = humidity  # %RH, or None
        # Streamed only while drying.
        rec = self._chamber_record() or {}
        # Resolved once so every derived field reads the same record.
        live, attributable, seen_t = self._chamber_live()
        # Or a stop would be undone by the next poll.
        fresh_for_this_cycle = (live
                                and seen_t > self._dry_adopt_after)
        if (temperature is None
            and fresh_for_this_cycle):
            temperature = rec.get("temp")
        status["temperature"] = temperature  # °C, or None when not drying
        # The arrays stay SLOTS_PER_UNIT wide so a stray slot 3 cannot fault.
        status["slots"] = self._published_slots()
        self._status_apply_measurements(status)
        # Like an FPS buffer (buff 0..100, 100 = compressed).
        mine = (self._following_lane is not None
                or _unit_tool_loaded(self))
        latest_own = latest if mine else None
        buff_src = self._buffer_frame(latest_own) if latest_own else None
        buff = buff_src.get("buff") if buff_src else None
        # From the 0x03 motion reply.
        odom = self._odom_now_mm() if bridge is not None else None
        status["odom_m"] = odom / 1000.0 if odom is not None else None
        status["follow_buff"] = buff
        status["buffer"] = buff  # FPS-style alias
        status["buffer_state"] = _buffer_state(buff)
        # 0 means follow_buff is still its seed, which reads as a satisfied buffer.
        status["follow_buff_reads"] = latest_own.get("buffn") if latest_own else None
        # A length <= 26 carries no buffer.
        status["follow_buff_replylen"] = latest_own.get("bufflen") if latest_own else None
        # follow_buff's mapping is wrong on an AMS HT.
        status["follow_buff_raw"] = buff_src.get("buffraw") if buff_src else None
        status["follow_state"] = latest_own.get("fstate") if latest_own else None
        # 0 means follow_state is the firmware's seed (4), not a confirmation.
        status["follow_state_reads"] = latest_own.get("fstaten") if latest_own else None
        # False while following means the arm is not landing.
        status["follow_arm_acked"] = self._follow_arm_acked(latest)
        # From "[AMS_COMMON]...ref:N".
        status["ams_ref"] = latest.get("amsref") if latest else None
        # presdrop climbing with presok flat means the guard discards replies. nexp = polled unit
        # count.
        status["poll_nexp"] = latest.get("nexp") if latest else None
        status["ht_mask"] = latest.get("htmask") if latest else None
        # The accepted reply length and raw byte[9], splitting "empty" from "wrong offset".
        _u = self._unit_entry(latest)
        status["pres_len"] = _u.get("preslen") if _u else None
        status["pres_byte"] = _u.get("presbyte") if _u else None
        status["pres_ok"] = latest.get("presok") if latest else None
        status["pres_drop"] = latest.get("presdrop") if latest else None
        status["pres_addr"] = latest.get("presaddr") if latest else None
        status["pres_want"] = latest.get("preswant") if latest else None
        # The op-04 state channel phase (~148 ms), the fastest way to see a transition.
        _ph = latest.get("phase") if latest else None
        status["ams_phase"] = _ph
        # Keep in step with the bridge firmware's phase numbering.
        status["ams_phase_name"] = {
            0: "idle 01/00", 1: "select 01/FF", 2: "drive 03/00",
            3: "arrived 03/00 tail 02", 4: "enter 09/7F", 5: "pre 07/00",
            6: "hold 07/7F", 7: "release 07/00", 8: "done 09/3F",
            9: "error 0F/00",
        }.get(_ph)
        status["follow_manual_off"] = bool(self._follow_manual_off)
        status["follow_when_loaded"] = bool(self.follow_when_loaded)
        status.update(self._bridge_identity())
        status["fw_version"] = self.fw_version
        status["fw_model"] = self.fw_model
        status["pull_back_mm"] = self.set_pull_back_mm()
        # Surfaced so a fault is inspectable after the pause.
        if bridge is not None:
            # Both boxed units share 0x0700, so the index separates a chain-mate's stall.
            _seq, ftext, famps = bridge.last_fault(unit=self.ams_index)
            status["ams_fault"] = ftext or None
            status["ams_motor_amps"] = famps or None
        status["follow_fault_hold"] = self._follow_fault_hold
        # polls climbing with frames flat = no answer to the drain.
        status["ams_narration_polls"] = latest.get("dbgpolls") if latest else None
        status["ams_narration_frames"] = latest.get("dbgframes") if latest else None
        status["ams_narration_texts"] = latest.get("dbgtexts") if latest else None
        # While 0, "the unit never said X" is a claim about the unit.
        status["ams_narration_cut"] = latest.get("dbgtrunc") if latest else None
        # snap_empty climbing with snap_replies flat = no answer within REPLY_TIMEOUT_US.
        status["ams_snap_replies"] = latest.get("snapn") if latest else None
        status["ams_snap_replies_p1"] = latest.get("snapn1") if latest else None
        status["ams_snap_empty"] = latest.get("snapempty") if latest else None
        status["following"] = (self._following_lane.name
                               if self._following_lane is not None else None)
        # Chamber telemetry streams only while a cycle runs, so it outranks the host flag.
        if fresh_for_this_cycle:
            self._dry_seen_live = True
            self._drying = True  # adopt it, so a panel STOP is armed
        elif (self._drying
              and attributable
              and self._dry_seen_live
              and not live):
            # Silent past the staleness window: the cycle finished or was stopped at the unit. One
            # started there later is a new cycle with its own time.
            self._drying = False
            self._dry_started_at = None
            self._dry_minutes = 0
            self._dry_rotate = 0
            self._dry_seen_live = False
            self.logger.info(f"{self.name}: drying finished (the unit stopped "
                             f"reporting chamber telemetry)")
        # An "[AMS_CHMB]err" for this attempt clears _drying unless the unit already reported live.
        started = self._dry_started_at
        minutes = self._dry_minutes

        refused_now = bridge.last_dry_error(self.ams_index) if bridge is not None else None
        settled = (started is not None
                   and (self.reactor.monotonic() - started) > DRY_REFUSE_GRACE)
        if (self._drying
            and refused_now
            and settled
            and not self._dry_seen_live):
            self._drying = False
            # Kept: a late start re-adopts, and dry_rotate needs the command (echo says rotate:0).
            if not self._dry_refusal_logged:
                self._dry_refusal_logged = True
                self.logger.info(f"{self.name}: not drying -- the unit refused: "
                                 f"{refused_now}")
        elif not refused_now:
            self._dry_refusal_logged = False
        self._drop_silent_dry(refused_now, started)
        self._finish_timed_dry(started, minutes, fresh_for_this_cycle)
        started = self._dry_started_at
        minutes = self._dry_minutes
        status["drying"] = bool(self._drying)
        # So a panel can show "starting" during the self-check.
        status["dry_confirmed"] = bool(self._dry_seen_live)
        # None for an adopted cycle: 0 would render as "finishing now".
        remaining = None
        if (self._drying
            and started is not None
            and minutes):
            remaining = max(0, int(minutes * 60 - (self.reactor.monotonic() - started)))
        status["dry_remaining"] = remaining
        status["dry_minutes"] = minutes or None
        # The unit's [AMS_CHMB] echo survives a restart and covers cycles this host did not start.
        cfg = bridge.last_dry_cfg(self.ams_index) if bridge is not None else None
        if (cfg
            and cfg.get("dur")):
            status["dry_minutes"] = int(cfg["dur"])
            if (self._drying
                and not remaining
                and started is not None):
                ran = self.reactor.monotonic() - started
                status["dry_remaining"] = max(0, int(cfg["dur"] * 60 - ran))
        u = self._unit_entry(latest) or {}
        # The unit's own countdown also covers a cycle this host did not start.
        if (self._drying
            and u.get("dryrem", 0) > 0):
            status["dry_remaining"] = u["dryrem"]
        # A first-gen AMS never answers 0x3C, so its humidity comes from the 0x04 reply.
        et, eh = u.get("envt"), u.get("envh")
        if (et is not None
            and int(et) > 0):
            status["temperature"] = float(int(et))
        # Likely different sensors, so fill-in only.
        if (status.get("humidity") is None
            and eh is not None
            and 0 <= int(eh) <= 100):
            status["humidity"] = int(eh)
        if not self.has_humidity:
            status["humidity"] = None

        # The unit echoes rotate:0,0 even for ROTATE=1, so the command wins for our own cycles.
        if (self._drying
            and started is not None):
            status["dry_rotate"] = 1 if self._dry_rotate else 0
        elif cfg:
            status["dry_rotate"] = 1 if cfg.get("rotate") else 0
        else:
            status["dry_rotate"] = None
        # Same 120 s staleness rule as the chamber temperature.
        status["has_heater"] = self.has_heater
        status["ams_model"] = self.ams_model
        status["dry_max_temp"] = self.dry_max_temp
        dry_target = None
        dry_state = None
        if fresh_for_this_cycle:
            dry_target = rec.get("target")
            dry_state = rec.get("state")
        if (dry_target is None
            and status.get("drying")):
            # A boxed dry deafens the bridge's receiver: use the echoed settings, else the command.
            if (cfg
                and cfg.get("tmpr")):
                dry_target = cfg.get("tmpr")
            elif self._dry_temp:
                dry_target = self._dry_temp
        status["dry_target"] = dry_target  # °C the AMS is driving to
        status["dry_state"] = dry_state
        # The external 24 V jack (~24 with adapter, ~0.5 without), only while the chamber streams.
        status["ext_supply_v"] = rec.get("ad_v")
        status["ext_supply_seen"] = rec.get("seen")
        # The same string AFC_BAMBU_HEATER_START would answer with, so a Dry button can gray out.
        status["dry_blocked"] = (self._bus_supply_conflict() if not self._drying else "") or None
        # Not gated on self._drying (host intent).
        status["dry_error"] = refused_now or self._dry_host_refusal or None
        # The HT narrates warnings on the same err channel, so mid-cycle it goes to dry_note.
        status["dry_note"] = ""
        if (status.get("dry_error")
            and status.get("drying")
            and (dry_state == 2
                 or status.get("dry_remaining"))):
            status["dry_note"] = status["dry_error"]
            status["dry_error"] = ""
        return status

    def _status_apply_measurements(self, status: dict) -> None:
        """
        Put each bay's remaining percent into its slot record.

        :param status: the status dict get_status is building
        """
        try:
            # Worked back from the lane's grams, which stay current and survive a restart.
            held_pct = self._held_measurements()
            targets = list(self._slots or []) + list(status.get("slots") or [])
            for sl in targets:
                idx = sl.get("index")
                if (idx is None
                    or not sl.get("present")):
                    continue
                pct = self._lane_remain_pct(idx, sl)
                if pct is not None:
                    sl["remain_pct"] = pct
                elif idx in held_pct:
                    sl["remain_pct"] = self._shown_remain_pct(idx, held_pct[idx])
        except Exception as e:
            self._log_fault("the remaining percent of the bays", e)

    def _slot_of(self, lane: Any) -> Optional[int]:
        """
        Return the 0-based AMS slot for a lane, or None if unmapped.

        :param lane: The AFC lane object
        :return Optional[int]: the slot index, or None
        """
        return self._slot_map.get(lane.name)

    def _buffer_frame(self, latest: dict) -> Optional[dict]:
        """
        Where a status frame holds this unit's buffer reading (`buff`, `buffraw`). A unit reports
        the buffer on its own cable, so a bridge that sends a reading per unit puts it in the
        unit's entry. Otherwise it is the frame's own, the last unit heard.

        :param latest: a bridge status frame
        :return Optional[dict]: the dict to read, or None when the bridge sends a reading per unit
        and has none for this one
        """
        own = None
        per_unit = False
        for u in latest.get("units") or []:
            if (not isinstance(u, dict)
                or "buff" not in u):
                continue
            per_unit = True
            if u.get("n") == self.ams_index:
                own = u
        if not per_unit:
            return latest
        # An idle spare or an unresolved UID sits at an index that is another unit's.
        if (self.pool
            or (self.unit_uid
                and not self._id_resolved)):
            return None
        return own

    def buffer_reading_live(self) -> bool:
        """
        Whether the bridge's last motion report was for this unit, which makes its buffer reading
        the newest of the units behind that buffer.

        :return bool: True while this unit is the one reported moving
        """
        if (self._bridge is None
            or self.pool):
            return False
        return (self._bridge is not None
                and self._bridge.motion_unit() == self.ams_index)

    def fps_buffer_value(self) -> Optional[float]:
        """
        AMS buffer as a 0.0..1.0 FPS/PSF reading for the virtual ADC pin.

        :return Optional[float]: 0.0..1.0, or None if no reading yet
        """
        latest = self._bridge.latest_status() if self._bridge else None
        if not latest:
            return None
        src = self._buffer_frame(latest)
        if src is None:
            return None
        b = src.get("buff")
        if b is None:
            return None
        # The firmware seeds the field at 100.
        if latest.get("buffn") == 0:
            return None
        v = b / 100.0  # compressed (100) -> 1.0, empty (0) -> 0.0
        return 0.0 if v < 0.0 else 1.0 if v > 1.0 else v

    def use_buffer(self, buffer: str, chip: str, assumed: bool = False) -> None:
        """
        Put this unit behind another buffer of its bridge: that buffer's chip takes the unit's
        reading, and the unit's lanes take the buffer.

        :param buffer: name of the [AFC_buffer] the unit is plumbed behind
        :param chip: name of the pin chip that reads that buffer
        :param assumed: True when it is not known that the unit is plumbed behind this buffer.
        Its reading then counts only while no other unit behind the buffer has one
        """
        if (buffer == self.buffer_name
            and chip == self.buffer_chip_name):
            self.buffer_assumed = assumed
            return
        chips = self.printer._bambu_buffer_chips
        # Both are looked up first, so a name that is not there leaves the unit where it was.
        taking = chips[chip]
        buffer_obj = self.printer.lookup_object(f"AFC_buffer {buffer}")
        self.buffer_assumed = assumed
        for held in chips.values():
            held.drop_unit(self)
        taking.add_unit(self)
        was = self.buffer_obj
        self.buffer_chip_name = chip
        self.buffer_name = buffer
        self.buffer_obj = buffer_obj
        for _name, lane in self.printer.lookup_objects("AFC_lane"):
            if lane.unit_obj is self:
                lane.set_buffer(self.buffer_obj)
        # Each buffer looks again for the units whose odometer gates it.
        for changed in (was, self.buffer_obj):
            if hasattr(changed, "rebind"):
                changed.rebind()

    def _in_idle_toolhead(self, lane: Any) -> bool:
        """
        Whether a lane's toolhead is known not to be the active one.

        :param lane: The lane to judge
        :return bool: True only when AFC names an active extruder and it is not the lane's
        """
        current = self.afc.function.get_current_extruder()
        return (bool(current)
                and lane.extruder_obj.th_extruder_name != current)

    def _tool_loaded_lane(self) -> Optional[Any]:
        """
        Return a lane on this unit threaded to a toolhead, the active extruder's first, or None.

        :return Optional[Any]: a tool-loaded, slot-mapped lane, or None
        """
        # AFC's threaded lane survives a G28 and a Klipper restart.
        # get_status publishes afc.current as "current_load".
        named = self.afc.current
        if (named
            and named in self.lanes
            and self._slot_of(self.lanes[named]) is not None):
            return self.lanes[named]
        idle = None
        for lane in self.lanes.values():
            if not lane.tool_loaded:
                continue
            if self._slot_of(lane) is None:
                continue
            # No on_shuttle() check: a docked toolhead answers False after a G28.
            if not self._in_idle_toolhead(lane):
                return lane
            if idle is None:
                idle = lane
        return idle

    def _printing_lane(self) -> Optional[Any]:
        """
        Return the lane of this unit that feeds the extruder printing now, or None.

        :return Optional[Any]: the slot-mapped lane in the active extruder, or None
        """
        current = self.afc.function.get_current_extruder()
        if not current:
            return None
        if self.afc.current:
            lane = self.lanes.get(self.afc.current)
            if (lane is None
                or self._slot_of(lane) is None):
                return None
            return lane
        for lane in self.lanes.values():
            if (lane.tool_loaded
                and lane.extruder_obj.th_extruder_name == current
                and self._slot_of(lane) is not None):
                return lane
        return None

    def _committed_lanes(self) -> list:
        """
        Lanes on this unit with filament in the feeder, or threaded to a toolhead.

        :return list: lanes that block rotation (empty if none)
        """
        out = []
        for lane in self.lanes.values():
            if (lane.tool_loaded
                or lane.loaded_to_hub):
                out.append(lane)
        return out

    def select_lane(self, lane: Any, sel_dir: bool = False, disable_selector: bool = False, *,
                    gcmd: AFCGcmd) -> Tuple[bool, int]:
        """
        Route this lane's AMS slot to the output.

        :param lane: The lane to select
        :param sel_dir: Whether this selection is part of a load (unused here)
        :param disable_selector: Whether to disable a selector motor afterwards (unused here)
        :param gcmd: command context of the selection; unused, the bridge does the move
        :return tuple: (ok, slot), ok False when the lane isn't mapped
        """
        slot = self._slot_of(lane)
        if (slot is None
            or self._bridge is None):
            return (False, -1)
        if not self._refilled_behind_tail(lane):
            self._bridge.send({"cmd": "select", "unit": self.ams_index, "slot": slot})
        return (True, slot)

    # `mm` is not a distance: a feed is one frame repeated until stop.
    def feed(self, lane: Any, mm: float, mmps: Optional[float] = None) -> bool:
        """
        Feed filament from a lane's slot toward the toolhead.

        :param lane: The lane to feed
        :param mm: Length to feed in mm
        :param mmps: Speed in mm/s, or None for the configured default
        :return bool: True if the command was issued
        """
        return self._move("feed", lane, mm, mmps if mmps is not None else NOMINAL_MMPS)

    @staticmethod
    def _bmcu_pull_back_mm(mm: float) -> float:
        """
        How far a BMCU pulls back for an unload of ``mm``: BMCU_PULL_SHORT_MM less, never under
        half of it.

        :param mm: the unload length, in mm
        :return float: the length the BMCU is asked to pull back, in mm
        """
        return mm - min(BMCU_PULL_SHORT_MM, mm / 2)

    def _ask_bmcu(self, frame: str, answer: Callable[[str], Any],
                  wait_s: float = PULL_BACK_WAIT_S) -> Any:
        """
        Send a BMCU one of its own short ops and wait for the answer.

        :param frame: the whole frame, in hex
        :param answer: reads the answer out of a bridge capture, None while it is not there
        :param wait_s: how long to wait for it, in seconds
        :return: what ``answer`` read, or None when the BMCU did not answer
        """
        reactor = self.afc.reactor
        with self._bridge._lock:
            self._bridge._last_raw_reply = ""
        self._bridge.send({"cmd": "raw", "hex": frame, "us": 100000})
        deadline = reactor.monotonic() + wait_s
        got = None
        while (got is None
               and reactor.monotonic() < deadline):
            reactor.pause(reactor.monotonic() + 0.05)
            with self._bridge._lock:
                rx = self._bridge._last_raw_reply
            got = answer(rx)
        return got

    def _tells_lanes(self) -> bool:
        """
        Whether this is a BMCU that tells each lane's state when it is asked.

        :return bool: True when it does
        """
        return pulls_home(self.fw_version, self.fw_model)

    def _bmcu_lane(self, lane: Any) -> Optional[LaneStatus]:
        """
        What a BMCU says of a lane right now.

        :param lane: the lane asked about
        :return LaneStatus: its state, or None when it did not answer
        """
        unit_id = mc_id_for_index(self.ams_index)
        slot = self._slot_of(lane)
        lanes = self._ask_bmcu(lane_status_frame(unit_id),
                               lambda rx: lane_status_answer(rx, unit_id), 0.2)
        return None if (lanes is None
                        or slot is None) else lanes[slot]

    def _bmcu_buffer(self, lane: Any) -> Optional[int]:
        """
        How far a BMCU lane's buffer is pressed right now.

        :param lane: the lane asked about
        :return int: percent, 50 at rest and 100 pushed full, or None when it did not answer
        """
        told = self._bmcu_lane(lane)
        return None if told is None else told.buffer

    def _grip_odom_mm(self, lane: Any) -> Optional[float]:
        """
        A lane's odometer around the extruder's draw. The bridge reads it only during a feed, which
        a BMCU that tells its lanes has left by then, so that one is asked.

        :param lane: the lane being loaded
        :return float: the odometer in mm, or None when it cannot be read
        """
        if not self._tells_lanes():
            return self._feed_odom_mm(lane)
        for _ in range(BMCU_GRIP_ASKS):
            told = self._bmcu_lane(lane)
            if told is None:
                continue
            if not told.feeding:
                return float(told.mm)
            # The answer is from before its feed was stopped, or the frames that stop it were lost
            # and it is pushing at the extruder gears. Sent again, they do no harm.
            self.logger.debug(f"{self.name}: the BMCU says that it still feeds {lane.name}; "
                              f"telling it to stop again")
            self.bridge_finish(lane)
        return None

    def _stage_mm(self, lane: Any) -> int:
        """
        How far past its inner switch a BMCU's lane waits for its next load: its `dist_hub`, and
        never less than the BMCU stages by itself.

        :param lane: the lane
        :return int: the length, in mm
        """
        return int(round(min(max(lane.dist_hub, STAGE_MM[0]), STAGE_MM[1])))

    def _staged_out(self, slot: Optional[int]) -> float:
        """
        How far past its home, where a BMCU stages a lane by itself, the BMCU last staged a slot.

        :param slot: the slot, 0-based
        :return float: the length, in mm, less than 0 for one moved back from there
        """
        _asked, now = self._bmcu_stage.get(slot, STAGE_MM[:1] * 2)
        return self._bmcu_out.get(slot, max(0.0, float(now - STAGE_MM[0])))

    def _unload_short_of(self, lane: Any) -> float:
        """
        How far a BMCU pulls a lane back from the extruder to leave it at its `dist_hub`.

        :param lane: the lane that is unloaded
        :return float: the length, in mm, or 0 to pull it all the way home
        """
        out = self._stage_mm(lane) - STAGE_MM[0]
        if (not out
            or self.afc_bowden_length == DEFAULT_BOWDEN_MM):
            return 0.0
        left = self.afc_unload_bowden_length - out
        return left if left >= PULL_BACK_MM[0] else 0.0

    def _stage_lengths(self) -> Dict[int, int]:
        """
        How far a BMCU is to stage each of its slots on an insert.

        :return dict: slot -> length in mm
        """
        return {slot: self._stage_mm(lane) if lane.load_to_hub else STAGE_MM[0]
                for lane in self.lanes.values()
                if (slot := self._slot_of(lane)) is not None}

    def _check_staging(self, eventtime: float) -> None:
        """
        Have a BMCU told how far to stage its lanes, when it does not know: it came online, or a
        lane's `dist_hub` changed. Also have it let go of a slot whose spool is gone.

        :param eventtime: reactor time
        """
        bridge = self._bridge
        if (bridge is None
            or not pulls_home(self.fw_version, self.fw_model)):
            return
        if (not bridge.is_connected()
            or not self._unit_online(bridge.latest_status())):
            self._bmcu_stage = {}
            self._bmcu_free.clear()
            # One that is back is asked for its pull back length again.
            self._pull_back_misses = 0
            return
        if (self._load_in_progress
            or self._unload_in_progress):
            # What the BMCU holds can change with it.
            self._bmcu_free.clear()
            return
        if (self._bmcu_telling
            or eventtime < self._bmcu_tell_at):
            return
        if (not self._maybe_held()
            and all(self._bmcu_stage.get(slot, (0, 0))[0] == want
                    for slot, want in self._stage_lengths().items())):
            return
        self._bmcu_telling = True
        self.afc.reactor.register_callback(lambda _et: self._tell_staging())

    def _tell_staging(self) -> None:
        """
        Tell a BMCU how far to stage each lane it was not told of yet, then have it let go of the
        slots whose spool is gone.
        """
        unit_id = mc_id_for_index(self.ams_index)
        try:
            for slot, want in self._stage_lengths().items():
                asked, was = self._bmcu_stage.get(slot, (0, 0))
                if asked == want:
                    continue
                now = None
                for _send in range(PULL_BACK_SENDS):
                    if (self._bridge is None
                        or self._load_in_progress
                        or self._unload_in_progress):
                        return
                    now = self._ask_bmcu(stage_frame(unit_id, slot, want),
                                         lambda rx: stage_answer(rx, unit_id, slot))
                    if now is not None:
                        break
                if now is None:
                    self._bmcu_tell_at = self.afc.reactor.monotonic() + BMCU_TELL_AGAIN_S
                    self.logger.debug(f"{self.name}: no answer to how far to stage slot "
                                      f"{slot + 1}; asking again in {BMCU_TELL_AGAIN_S:.0f}s")
                    return
                if (was
                    and self._prev_present[slot]):
                    # What is staged now stays where it is.
                    self._bmcu_out.setdefault(slot, max(0.0, float(was - STAGE_MM[0])))
                self._bmcu_stage[slot] = (want, now)
                self.logger.debug(f"{self.name}: the BMCU stages slot {slot + 1} to {now}mm")
            if not self._free_slots():
                self._bmcu_tell_at = self.afc.reactor.monotonic() + BMCU_TELL_AGAIN_S
        finally:
            self._bmcu_telling = False

    def _maybe_held(self) -> List[int]:
        """
        The slots a BMCU may still hold in use although their spool is gone and no toolhead has
        their lane.

        :return list: the slots, 0-based, without those it is known not to hold
        """
        if (not self._presence_ok
            or self._load_in_progress
            or self._unload_in_progress):
            return []
        return [slot for lane in self.lanes.values()
                if (slot := self._slot_of(lane)) is not None
                and slot not in self._bmcu_free
                and not lane.tool_loaded
                and not self._slots[slot].get("present")]

    def _free_slots(self) -> bool:
        """
        Have a BMCU let go of the slots it holds for a spool that is gone. It holds one after its
        spool ran out, or was pulled out by hand, and pulls no new spool in while it does.

        :return bool: False when it did not answer
        """
        if not self._maybe_held():
            return True
        unit_id = mc_id_for_index(self.ams_index)
        lanes = self._ask_bmcu(lane_status_frame(unit_id),
                               lambda rx: lane_status_answer(rx, unit_id))
        if lanes is None:
            return False
        for slot in self._maybe_held():
            if lanes[slot].held:
                self.logger.debug(f"{self.name}: slot {slot + 1} is empty and the BMCU still "
                                  f"holds it in use; having it let go")
                lane = self._lane_for_slot(slot)
                # An assist that is on would have it hold the slot again.
                if lane is self._runout_drain:
                    self._end_runout_drain("it has left the BMCU")
                elif lane is self._following_lane:
                    self.set_feed_assist(lane, False)
                if not self._let_go(slot):
                    return False
            self._bmcu_free.add(slot)
            self._bmcu_held.discard(slot)
        return True

    def _wait_staged(self, lane: Any) -> None:
        """
        Wait until a BMCU has staged a lane, so that a load or a move of a spool that just went in
        begins where the BMCU leaves it.

        :param lane: the lane that is loaded or moved
        """
        slot = self._slot_of(lane)
        if (slot is None
            or not pulls_home(self.fw_version, self.fw_model)):
            return
        unit_id = mc_id_for_index(self.ams_index)
        frame = lane_status_frame(unit_id)
        reactor = self.afc.reactor
        end = (reactor.monotonic() + self._stage_mm(lane) / PULL_BACK_MMPS
               + PULL_BACK_MARGIN_S)
        waited = False
        while reactor.monotonic() < end:
            lanes = self._ask_bmcu(frame, lambda rx: lane_status_answer(rx, unit_id))
            if (lanes is None
                or not lanes[slot].staging):
                return
            if not waited:
                self.logger.debug(f"{self.name}: waiting for the BMCU to stage {lane.name}")
            waited = True
            reactor.pause(reactor.monotonic() + BMCU_STATUS_S)

    def _stage_again(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Have a BMCU stage a spool that went in while it still held the lane in use for the last
        one. It does not do that by itself, so the load would begin short of where it leaves a lane.

        :param lane: the lane that is loaded
        :param gcmd: command context the lane select runs through
        """
        slot = self._slot_of(lane)
        # Loading a lane lets the others go.
        self._bmcu_held.clear()
        if (slot not in self._bmcu_unstaged
            or not self._is_bmcu()):
            return
        self.logger.debug(f"{self.name}: having the BMCU stage {lane.name}'s new spool")
        self.select_lane(lane, gcmd=gcmd)
        if not self._pull_home(lane):
            # This load is not the length of the path.
            self._bmcu_unsure.add(slot)
        self._bmcu_unstaged.discard(slot)

    def _let_go(self, slot: int) -> bool:
        """
        Have a BMCU let go of a lane. That also ends its pull back, which a stop does not do.

        :param slot: the lane, 0-based
        :return bool: True once it says that it no longer holds the lane
        """
        unit_id = mc_id_for_index(self.ams_index)
        frame = lane_status_frame(unit_id, reset=slot)
        # The frame or its answer can be lost on a busy bus.
        for _send in range(PULL_BACK_SENDS):
            lanes = self._ask_bmcu(frame, lambda rx: lane_status_answer(rx, unit_id))
            if (lanes is not None
                and not lanes[slot].held):
                return True
        return False

    @staticmethod
    def _pull_slips(told: List[LaneStatus]) -> bool:
        """
        Whether a BMCU's gear slips on the filament it pulls back. Its odometer turns with the gear
        and goes on counting, so only the buffer can tell.

        :param told: what the BMCU said of the lane since the pull back began, the latest last
        :return bool: True when the gear has slipped over the last BMCU_SPIN_MM
        """
        now = told[-1].mm
        levels = [at.buffer for at in told if at.mm - now <= BMCU_SPIN_MM]
        return (told[0].mm - now >= BMCU_SPIN_MM
                and min(levels) >= BMCU_SPIN_PCT[0]
                and max(levels) <= BMCU_SPIN_PCT[1]
                and max(levels) - min(levels) <= BMCU_SPIN_BAND_PCT)

    def _pull_home(self, lane: Any, short_of: float = 0.0,
                   extruder_back: Optional[Callable[[], None]] = None,
                   take_out: bool = False, select: bool = False) -> Optional[bool]:
        """
        Pull a BMCU's lane back until its own inner switch lets go and it stages the filament again.
        Its odometer can count short, so a length does not bring the tip back to the same place.

        :param lane: the lane to pull back
        :param short_of: stop after this many mm when the switch has not let go by then, 0 to go on
        :param extruder_back: turns the extruder back; called once the BMCU has answered, right
        before it pulls, so that neither waits for the other
        :param take_out: stage it no farther than its home, to be taken out
        :param select: select the lane first, right before it pulls: until it is told to pull, a
        BMCU feeds a selected lane forward
        :return bool: True once it is staged or that far back, False when it did not get there, None
        when this BMCU cannot do it
        """
        slot = self._slot_of(lane)
        if (self._bridge is None
            or slot is None
            or not pulls_home(self.fw_version, self.fw_model)):
            return None
        want = short_of or min(max(2 * self.afc_unload_bowden_length, DEFAULT_BOWDEN_MM),
                               PULL_BACK_MM[1])
        limit = self._set_pull_back(want, PULL_OUT if take_out else PULL_HOME)
        if limit is None:
            return None
        unit_id = mc_id_for_index(self.ams_index)
        frame = lane_status_frame(unit_id)
        reactor = self.afc.reactor
        for other, at in enumerate(self._bmcu_lanes or []):
            if (other != slot
                and at.held):
                # The BMCU pulls back the lane it holds, whichever one is asked for.
                self.logger.debug(f"{self.name}: having the BMCU let go of slot {other + 1}")
                self._ask_bmcu(lane_status_frame(unit_id, reset=other),
                               lambda rx: lane_status_answer(rx, unit_id))
        if extruder_back is not None:
            extruder_back()
        if select:
            self._bridge.send({"cmd": "select", "unit": self.ams_index, "slot": slot})
        self.retract(lane, want)
        now = sent = reactor.monotonic()
        began = None if self._bmcu_lanes is None else self._bmcu_lanes[slot].mm
        start_by = now + BMCU_PULL_START_S
        end = now + (limit + self._stage_mm(lane)) / PULL_BACK_MMPS + PULL_BACK_MARGIN_S
        started, still, let_go = False, 0, False
        top: Optional[int] = began
        low: Optional[int] = None
        now_at: Optional[LaneStatus] = None
        levels: List[str] = []
        told: List[LaneStatus] = []
        slips = False
        while now < end:
            lanes = self._ask_bmcu(frame, lambda rx: lane_status_answer(rx, unit_id))
            now = reactor.monotonic()
            if lanes is not None:
                now_at = lanes[slot]
                levels.append(f"{now_at.mm}:{now_at.buffer}")
                top = now_at.mm if top is None else max(top, now_at.mm)
                low = now_at.mm if low is None else min(low, now_at.mm)
                if self._splitter_sees(lane):
                    self._bmcu_clear_at = None
                elif self._bmcu_clear_at is None:
                    self._bmcu_clear_at = now_at.mm
                if began is None:
                    began = now_at.mm
                told.append(lanes[slot])
                slips = self._pull_slips(told)
                if slips:
                    break
                # A short pull back can be over between two answers.
                started = (started
                           or now_at.busy
                           or now_at.mm <= began - BMCU_PULLED_MM)
                if (not started
                    and now - sent >= BMCU_PULL_AGAIN_S):
                    # The select is one frame. Lost on the bus, the BMCU ignores the pull back.
                    self.logger.debug(f"{self.name}: {lane.name} has not started to pull back; "
                                      f"selecting it again")
                    self._bridge.send({"cmd": "select", "unit": self.ams_index, "slot": slot})
                    self.retract(lane, want)
                    sent = now
                # Its switch can be open too shortly to be seen, but not its staging.
                let_go = (let_go
                          or now_at.staging)
                # It is idle for a moment between the pull back and the staging.
                still = 0 if now_at.busy else still + 1
                if (started
                    and still >= 2):
                    break
            if (not started
                and now >= start_by):
                break
            reactor.pause(now + BMCU_STATUS_S)
            now = reactor.monotonic()
        self.stop()
        if slips:
            self.logger.warning(f"{self.name}: the BMCU's gear slips on {lane.name}'s filament, so "
                                f"its pull back was stopped. A little pull by hand can free the "
                                f"filament. Clean the gear, and look for drag in the tube.")
            self._let_go(slot)
        # One moved back a length can end right at its switch, where the BMCU leaves it.
        home = (started
                and not slips
                and now_at is not None
                and (now_at.staged
                     or (take_out
                         and short_of > 0))
                and not now_at.busy
                and not now_at.failed)
        moved = (top or 0) - (low or 0)
        self._bmcu_ended = low or 0
        how = "to its switch and staged" if home else "without being staged"
        if (home
            and short_of
            and not let_go):
            home = moved >= BMCU_PULL_SHARE * short_of
            how = f"of {short_of:.0f}mm"
            if home:
                self._bmcu_parked[slot] = float(moved)
        elif home:
            self._bmcu_parked.pop(slot, None)
            self._bmcu_out.pop(slot, None)
            self._bmcu_unstaged.discard(slot)
            if take_out:
                self._bmcu_out[slot] = 0.0
        if home:
            self._bmcu_unsure.discard(slot)
            self._bmcu_held.discard(slot)
        self.logger.debug(f"{self.name}: {lane.name} pulled back {moved}mm {how}; "
                          f"mm:percent {' '.join(levels[::4])}")
        return home

    def _splitter_reads(self, lane: Any) -> List[Tuple[str, bool]]:
        """
        What each switch at the splitter reads now: a hub's own switch, and the inlet of a filament
        switch.

        :param lane: the lane that runs through them
        :return list: (the switch, for a message; whether it sees filament), empty with no switch
        """
        reads = []
        hub = afcBambuAMS._splitter_switch(lane)
        if hub is not None:
            reads.append((f"[AFC_hub {hub.name}]", bool(hub.state)))
        now = self.afc.reactor.monotonic()
        for _name, switch in self.printer.lookup_objects("AFC_BridgeBox_switch"):
            inlet = switch.inlet_of(self.name)
            if inlet is None:
                continue
            sees = switch.get_status(now)["inlets"][inlet]["filament"]
            # None while the switch does not answer.
            if sees is not None:
                reads.append((f"inlet {inlet} of filament switch {switch.name}", bool(sees)))
        return reads

    def _splitter_sees(self, lane: Any) -> str:
        """
        Whether a switch at the splitter sees filament now. The odometer turns on filament that is
        stuck too, so it cannot say that the filament moved.

        :param lane: the lane that is pulled back
        :return str: the switch that sees it, for a message, "" when none does
        """
        return next((where for where, sees in self._splitter_reads(lane) if sees), "")

    def _splitter_misses(self, lane: Any) -> str:
        """
        Whether a switch at the splitter reads empty, so a lane that was fed is not past it.

        :param lane: the lane that was fed
        :return str: the switch that does not see it, for a message, "" when none reads empty
        """
        return next((where for where, sees in self._splitter_reads(lane) if not sees), "")

    def _splitter_holds(self, lane: Any) -> str:
        """
        Whether a switch at the splitter still sees filament once it had time to read empty.

        :param lane: the lane that was pulled back
        :return str: the switch that sees it, for a message, "" when none does
        """
        reactor = self.afc.reactor
        end = reactor.monotonic() + SWITCH_CLEAR_S
        while True:
            where = self._splitter_sees(lane)
            if (not where
                or reactor.monotonic() >= end):
                return where
            reactor.pause(reactor.monotonic() + 0.1)

    def _clear_splitter(self, lane: Any, extruder_back: Callable[[], None],
                        gcmd: AFCGcmd) -> bool:
        """
        Pull a BMCU's lane that stopped on its length on until it is `hub_clear_move_dis` past the
        switch at the splitter, as every other unit leaves its hub. One that still sees the
        filament gets a few short pulls to clear, with the extruder turning back too. A lane the
        BMCU calls home while that switch still sees it is pulled home again.

        :param lane: the lane that was pulled back
        :param extruder_back: turns the extruder back
        :param gcmd: command context the unload runs within
        :return bool: True when no switch sees the filament, False when the unload failed
        """
        slot = self._slot_of(lane)
        clear_mm = getattr(lane.hub_obj, "hub_clear_move_dis", HUB_CLEAR_MM)
        for _try in range(HUB_CLEAR_TRIES):
            where = self._splitter_holds(lane)
            if slot not in self._bmcu_parked:
                # One that is back in its bay has nothing left to pull.
                if not where:
                    break
                # The lane's own switch let go for a moment on the way, and the BMCU took that for
                # the end of the filament.
                self.logger.debug(f"{self.name}: the BMCU calls {lane.name} home, but {where} "
                                  f"still sees it; pulling it back again")
                if not self._pull_home(lane, extruder_back=extruder_back, take_out=True,
                                       select=True):
                    break
                continue
            at = self._bmcu_ended
            clear_at = at if (where
                              or self._bmcu_clear_at is None) else self._bmcu_clear_at
            more = clear_mm - (clear_at - at)
            if more < PULL_BACK_MM[0]:
                break
            self.logger.debug(f"{self.name}: {lane.name} is {clear_at - at}mm past the splitter"
                              f"{f', {where} still sees it' if where else ''}; pulling back "
                              f"{more:.0f}mm more")
            parked = self._bmcu_parked.pop(slot)
            done = self._pull_home(lane, more, extruder_back if where else None, select=True)
            if not done:
                self._bmcu_parked[slot] = parked
                break
            if slot in self._bmcu_parked:
                self._bmcu_parked[slot] = parked + at - self._bmcu_ended
        return not self._bmcu_left_behind(lane, gcmd)

    def _bmcu_left_behind(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Fail the unload of a BMCU's lane that a switch at the splitter still sees.

        :param lane: the lane that was pulled back
        :param gcmd: command context the unload runs within
        :return bool: True when the unload failed
        """
        where = self._splitter_holds(lane)
        if not where:
            return False
        self.logger.debug(f"{self.name}: {where} still sees {lane.name}")
        self.afc.error.handle_lane_failure(
            lane, f"Unload failed: the BMCU pulled, but {where} still sees {lane.name}, so its "
            f"filament did not come back that far. Free it at the toolhead (heat, then retract), "
            f"then run {self.get_lane_reset_command(lane, 0.0)}.",
            pause=self.afc.function.in_print(), gcmd=gcmd)
        return True

    def _clear_bmcu_jam(self) -> None:
        """
        Clear a jam a BMCU lane holds from its feed: until then it pulls back only 100mm.
        """
        if not pulls_home(self.fw_version, self.fw_model):
            return
        unit_id = mc_id_for_index(self.ams_index)
        lanes = self._ask_bmcu(lane_status_frame(unit_id),
                               lambda rx: lane_status_answer(rx, unit_id))
        self._bmcu_lanes = lanes
        for slot, lane in enumerate(lanes or []):
            if lane.jammed:
                self.logger.debug(f"{self.name}: slot {slot + 1} holds a jam from its feed; "
                                  f"clearing it")
                self._ask_bmcu(lane_status_frame(unit_id, reset=slot),
                               lambda rx: lane_status_answer(rx, unit_id))
                # That lets the lane go too, and it pulls back only a selected one.
                self._bridge.send({"cmd": "select", "unit": self.ams_index, "slot": slot})

    def _set_pull_back(self, mm: float, home: int = PULL_LENGTH) -> Optional[int]:
        """
        Tell a BMCU that takes its pull back length from the host to pull back ``mm`` on its next
        retract. It keeps a length until it is powered off and a stop does not end its pull back,
        so every retract of one is sent its own. Any other unit pulls back what its own firmware
        does, so it is sent nothing.

        :param mm: the retract length, in mm
        :param home: PULL_HOME or PULL_OUT to end at the lane's inner switch instead, at the most
        after ``mm``
        :return int: the length the BMCU pulls back, in mm, or None when it was not told one
        """
        if (self._bridge is None
            or self._pull_back_misses >= PULL_BACK_TRIES
            or not takes_pull_back(self.fw_version, self.fw_model)):
            return None
        self._clear_bmcu_jam()
        lo, hi = PULL_BACK_MM
        want = int(round(min(max(mm, lo), hi)))
        unit_id = mc_id_for_index(self.ams_index)
        frame = pull_back_frame(unit_id, want, home)
        got = None
        # A frame can be lost on a busy bus, so it goes out again before it counts as unanswered.
        for _send in range(PULL_BACK_SENDS):
            got = self._ask_bmcu(frame, lambda rx: pull_back_answer(rx, unit_id))
            if got is not None:
                break
        if got is None:
            self._pull_back_misses += 1
            held = self._pull_back_held
            if (held is not None
                and held <= want):
                self.logger.debug(f"{self.name}: no answer to the pull back length (bus id "
                                  f"0x{unit_id:02x}), so it pulls back the {held}mm it was last "
                                  f"told")
                return held
            self.logger.debug(f"{self.name}: no answer to the pull back length (bus id "
                              f"0x{unit_id:02x}), so it pulls back its own length")
            return None
        self._pull_back_misses = 0
        now, taken = got
        self._pull_back_held = now
        if taken:
            self.logger.debug(f"{self.name}: the BMCU pulls back {now}mm")
        else:
            self.logger.warning(f"{self.name}: the BMCU refused a pull back of {want}mm and "
                                f"pulls back {now}mm")
        return now

    def retract(self, lane: Any, mm: float, mmps: Optional[float] = None) -> bool:
        """
        Retract filament back into a lane's slot.

        :param lane: The lane to retract
        :param mm: Length to retract in mm
        :param mmps: Speed in mm/s, or None for the configured default
        :return bool: True if the command was issued
        """
        return self._move("retract", lane, mm, mmps if mmps is not None else NOMINAL_MMPS)

    def _move(self, cmd: str, lane: Any, mm: float, mmps: float) -> bool:
        """
        Issue a feed/retract bridge command with a clamped speed.

        :param cmd: "feed" or "retract"
        :param lane: The lane to move
        :param mm: Length in mm
        :param mmps: Requested speed in mm/s (clamped to max_speed)
        :return bool: True if the command was issued
        """
        slot = self._slot_of(lane)
        if (slot is None
            or self._bridge is None):
            return False
        self._bridge.send({"cmd": cmd, "unit": self.ams_index, "slot": slot, "mm": round(mm, 2),
                           "mmps": round(clamp_speed(mmps, MAX_MMPS), 2)})
        return True

    def set_feed_assist(self, lane: Any, on: bool) -> bool:
        """
        Start/stop the AMS self-centering follower for a lane.

        :param lane: The lane to assist
        :param on: True to engage the follower, False to stop it
        :return bool: True if the command was issued
        """
        slot = self._slot_of(lane)
        if (slot is None
            or self._bridge is None):
            return False
        self._bridge.send({"cmd": "assist", "unit": self.ams_index, "slot": slot, "on": bool(on)})
        # A fresh extruder baseline, so the first sample after an engage is not a jump.
        if on:
            self._following_lane = lane
            self._follow_last_e = None
        elif self._following_lane is lane:
            self._following_lane = None
            self._follow_last_e = None
        return True

    def _check_link_loss(self, gcmd: AFCGcmd) -> None:
        """
        Pause the print when the bridge has gone silent, or only warn with `fault_pause` off.

        :param gcmd: command context the pause runs through
        """
        if (not self.link_loss_pause_s
            or self._bridge is None):
            return
        quiet = self._bridge.silent_for()
        if (quiet is None
            or quiet < self.link_loss_pause_s):
            # Cleared here, not on resume, so a link that drops twice pauses twice.
            self._link_loss_paused = False
            return
        if self._link_loss_paused:
            return
        # No toolhead is printing mid tool change.
        if (self.afc.in_toolchange
            and self._gcode_running()):
            return
        lane = self._printing_lane()
        if (lane is None
            or not self.afc.function.in_print()):
            return
        self._link_loss_paused = True
        if self.fault_pause:
            then = ("Pausing: the extruder would go on pulling against an AMS that is no longer "
                    "being driven. The link reconnects by itself -- resume once it is back.")
        else:
            then = ("The print goes on, so the extruder pulls against an AMS that is no longer "
                    "being driven. The link reconnects by itself -- pause the print if it stays "
                    "away.")
        self._raise_ams_fault(lane, f"{self.name}: the BridgeBox has sent nothing for "
                              f"{quiet:.0f}s while printing. {then}", recover=False, gcmd=gcmd)

    def _fault_quiet(self) -> bool:
        """
        Whether a stall was raised within the last FAULT_QUIET_S.

        :return bool: True while the follow-up reports of that stall arrive
        """
        return time.monotonic() < self._fault_quiet_until

    def _take_overfeed(self, lane: Any) -> bool:
        """
        Consume an unread assist stall that ended with the buffer squeezed.

        :param lane: The lane currently followed
        :return bool: True if the stall was an overfeed and has been handled
        """
        seq, text, _amps = self._bridge.last_fault(self.ams_index)
        if seq == self._fault_seen:
            return False
        pos = _overfeed_stall(text)
        if pos is None:
            return False
        self._fault_seen = seq
        self._note_overfeed(lane, pos[0], pos[1])
        return True

    def _overfeed_active(self) -> bool:
        """
        Whether the AMS is still parked from an assist timeout.

        :return bool: True within ASSIST_TIMEOUT_LATCH_S of the timeout
        """
        if self._overfeed_lane is None:
            return False
        return time.monotonic() < self._overfeed_until

    def _note_overfeed(self, lane: Any, start: float, end: float) -> None:
        """
        Log an assist that timed out with the buffer nearly full, and leave the follower armed.

        :param lane: The lane the AMS was assisting
        :param start: Buffer position when the assist started
        :param end: Buffer position when it stopped
        """
        now = time.monotonic()
        self._fault_quiet_until = now + self.FAULT_QUIET_S
        self._overfeed_lane = lane
        self._overfeed_until = now + self.ASSIST_TIMEOUT_LATCH_S
        self.logger.debug(f"{self.name}: {lane.name}: the AMS's assist timed out "
                          f"before the buffer filled (buffer {start:.2f} -> {end:.2f}). Not "
                          f"a jam; the follower re-arms once the AMS recovers and the "
                          f"extruder pulls.")

    def _raise_ams_fault(self, lane: Any, msg: str, recover: bool = True, *,
                         gcmd: AFCGcmd) -> None:
        """
        Report a stall and, when configured to pause, hold the follower off.

        :param lane: The lane that stalled
        :param msg: Operator-facing description of the fault
        :param recover: Whether there is something to clear, so a mid-print pause asks for that and
        may run auto error recovery
        :param gcmd: command context the pause runs through
        """
        self._fault_quiet_until = time.monotonic() + self.FAULT_QUIET_S
        self._overfeed_lane = None
        if not self.fault_pause:
            self.logger.warning(msg)
            return
        self._follow_fault_hold = True
        self._follow_fault_saw_pause = False
        # So the reload on resume targets the slot that stalled.
        self._fault_lane = lane
        # So "declared" never means a leftover from the last fault.
        self._declared_since_fault = False
        # The odometer range locates the jam.
        self._odom_lo = None
        self._odom_hi = None
        self.set_feed_assist(lane, False)
        printing = self._print_running()
        if (printing
            and recover):
            msg += "\nOnce cleared, click resume to continue printing"
        # PAUSE moves Z, which raises outside a print or unhomed, and an escape from the follower
        # timer shuts Klipper down.
        try:
            self.afc.error.AFC_error(msg, pause=printing, gcmd=gcmd)
        except Exception as e:
            self.logger.warning(f"{self.name}: stall fault reported but the pause "
                                f"could not run ({e}); left the follower held. Original: {msg}")
            self.logger.debug(f"{self.name}: the pause for a stall",
                              traceback=traceback.format_exc())
        # RESUME alone would print air.
        if printing:
            self._resume_needs_reload = True
            if recover:
                self._maybe_auto_recover(lane)

    def _maybe_auto_recover(self, lane: Any) -> None:
        """
        Run the printer's own recovery for a stalled lane, if enabled.

        :param lane: The lane that stalled
        """
        if not self.auto_error_recovery:
            return
        if self._auto_recover_armed:
            return
        self._auto_recover_armed = True
        self._in_auto_recover = True
        self.logger.info(f"{self.name}: auto error recovery for {lane.name} -- "
                         f"unloading (cut, retract, unload) and reloading the same spool, "
                         f"then resuming the print if the reload takes. "
                         f"Disable with auto_error_recovery: False.")

        def _done(rv: float) -> float:
            """
            Clear the in-progress flag on every exit from the attempt.

            :param rv: the value to hand back to the caller
            :return float: rv, unchanged
            """
            self._in_auto_recover = False
            return rv

        def _run(eventtime: float) -> float:
            """
            Reactor callback: queue the recovery unload+reload g-code.

            :param eventtime: reactor time of this firing
            :return float: reactor.NEVER on every exit
            """
            _n = lane.name
            # AFC's own macros own the cutter and the toolhead.
            try:
                # UNSET_LANE_LOADED moves nothing and would leave the cut strand in the path.
                self.afc.run_script(f"TOOL_UNLOAD LANE={_n}", "callback")
                unloaded = not lane.tool_loaded
                # CHANGE_TOOL on a lane still loaded does nothing, and the resume below would then
                # continue a print nothing was done for.
                if unloaded:
                    self.afc.run_script(f"CHANGE_TOOL LANE={_n}", "callback")
            except Exception as e:
                self.logger.warning(f"{self.name}: auto error recovery for {_n} "
                                    f"could not run ({e}); the lane is still paused and held. "
                                    f"Recover it by hand.")
                self.logger.debug(f"{self.name}: the auto error recovery of {_n}",
                                  traceback=traceback.format_exc())
                return _done(self.afc.reactor.NEVER)
            if not unloaded:
                self.logger.warning(f"{self.name}: auto error recovery for {_n} "
                                    f"stopped: the unload did not take, so {_n} is still at the "
                                    f"toolhead. The print stays PAUSED. Check the lane and the "
                                    f"toolhead, then resume.")
                return _done(self.afc.reactor.NEVER)
            # The AMS retries by itself, and unit_load_lane's reload already retries twice.
            if self._declared_since_fault:
                self.logger.warning(
                    f"{self.name}: {_n} -- the unit has given up "
                    f"(state 7). Parked; the print stays PAUSED. Clear the jam "
                    f"and resume. {self._jam_location()}".rstrip())
                return _done(self.afc.reactor.NEVER)
            # The RESUME wrap refuses to continue into an empty toolhead.
            if not lane.tool_loaded:
                # The unit already retried and is held in error.
                self.logger.warning(
                    f"{self.name}: {_n} did NOT reload -- the AMS is "
                    f"HELD IN ERROR and will not try again on its own. Clear "
                    f"the jam, then press resume: that is what tells it to load."
                    + (f" {self._jam_location()}" if self._jam_location() else "")
                    + ("" if self.afc.function.is_paused() else
                       " NOTE: the print is no longer paused and the toolhead "
                       "is empty."))
                return _done(self.afc.reactor.NEVER)
            # This fault is dealt with.
            self._resume_needs_reload = False
            self._auto_recover_armed = False
            if not self.afc.function.is_paused():
                self.logger.info(f"{self.name}: {_n} is reloaded and ready; the "
                                 f"print was not paused, so there is nothing to resume.")
                return _done(self.afc.reactor.NEVER)
            limit = self.auto_error_recovery_limit
            resumed = self._auto_resume_count
            if resumed >= limit:
                self.logger.warning(f"{self.name}: {_n} is reloaded and ready, but "
                                    f"this print has already been resumed automatically "
                                    f"{resumed} time(s) "
                                    f"(auto_error_recovery_limit: {limit}). THE PRINT IS STILL "
                                    f"PAUSED -- a jam that keeps coming back needs a person. "
                                    f"Press resume when you are ready; that also clears the count.")
                return _done(self.afc.reactor.NEVER)
            self._auto_resume_count = resumed + 1
            try:
                # Queued, never inline from the follower's timer.
                self.afc.run_script("RESUME", "callback")
            except Exception as e:
                self.logger.warning(f"{self.name}: {_n} is reloaded but the resume "
                                    f"failed ({e}); the print stays PAUSED. Press resume when "
                                    f"you are ready.")
                self.logger.debug(f"{self.name}: the resume after the recovery of {_n}",
                                  traceback=traceback.format_exc())
                return _done(self.afc.reactor.NEVER)
            self.logger.info(f"{self.name}: {_n} is reloaded and the print has "
                             f"been RESUMED automatically "
                             f"({self._auto_resume_count} of {limit} this print). Disable "
                             f"with auto_error_recovery_limit: 0.")
            return _done(self.afc.reactor.NEVER)

        self.afc.reactor.register_callback(_run, self.afc.reactor.monotonic() + 1.0)

    #: Seconds a UID may stay unresolved before warning.
    CHAIN_RESOLVE_WARN_S = 30.0

    def _check_chain_resolve(self, eventtime: float) -> None:
        """
        Warn once if this unit's UID never resolves to a chain index.

        :param eventtime: Reactor event time
        """
        if (not self._announce_deferred
            or self._id_resolved):
            return
        t0 = self._announce_defer_t0
        if (not t0
            or eventtime - t0 < self.CHAIN_RESOLVE_WARN_S):
            return
        if self._announce_defer_warned:
            return
        self._announce_defer_warned = True
        self.logger.warning(f"{self.name}: UID {self.unit_uid} still has no chain "
                            f"index after {self.CHAIN_RESOLVE_WARN_S:.0f}s -- this unit is not "
                            f"answering the bus, so its registrations have not been sent. "
                            f"Check it is powered and chained; AFC_BAMBU_UIDS shows the map.")

    def _fault_hold_active(self) -> bool:
        """
        Whether the stall hold is still suppressing the follower auto-arm.

        :return bool: True while the follower must stay disengaged
        """
        if not self._follow_fault_hold:
            return False
        if self.afc.function.is_paused():
            self._follow_fault_saw_pause = True
            return True
        # Outside a print no pause will come, so release rather than hold the follower off.
        if (not self._follow_fault_saw_pause
            and self.afc.function.in_print()):
            return True
        was_printing = self._follow_fault_saw_pause
        self._follow_fault_hold = False
        # One attempt per fault, not per print.
        if not self._in_auto_recover:
            self._auto_recover_armed = False
        self._follow_fault_saw_pause = False
        self.logger.debug(
            f"{self.name}: "
            + ("print resumed, re-arming the follower."
               if was_printing else
               "no print to resume, releasing the follower hold."))
        return False

    def _check_ams_fault(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Raise an AFC error when the AMS reports it stalled.

        :param lane: The lane currently followed
        :param gcmd: command context the pause runs through
        """
        # This runs inside the follower's timer, which a fault reporter must never stop.
        if (not self.fault_detect
            or self._bridge is None):
            return
        # Boxed units share 0x0700, so a bridge-wide read would report a chain-mate's stall.
        seq, text, amps = self._bridge.last_fault(self.ams_index)
        if seq == self._fault_seen:
            return
        # Marked seen before the unload and drying skips, or a fault from then raises at the first
        # check after (a bridge reboot's "state:6" mid-dry paused the next print once the dry
        # ended).
        self._fault_seen = seq
        if (self._unload_in_progress
            or self._drying):
            return
        if not text:
            return
        if self._fault_quiet():
            return
        pos = _overfeed_stall(text)
        if pos is not None:
            self._note_overfeed(lane, pos[0], pos[1])
            return
        low = text.lower()
        if (self._overfeed_active()
            and not _STALL_WORDS_RE.search(low)):
            # The unit is still parked from the assist timeout, not reporting a new jam.
            self.logger.debug(f"{self.name}: {lane.name}: still parked from the "
                              f"assist timeout, not a new stall: {_fault_reason(text)}")
            return
        # The scan's pull-in finishing, not a failure.
        if "stall exit" in low:
            return
        # Capacity calibration pulls the spool to a hard stop to measure it, a normal step.
        if "calib" in low:
            return
        current = f", motor {amps:.2f}A" if amps else ""
        # "err_code: 0 -> 23" on HT, "err_code:0x00->0x80" on AMS 2.
        code, _ = self._bridge.last_err_code(self.ams_index)
        err = f", err_code {code}" if code else ""
        msg = (f"{self.name}: AMS reported a stall on {lane.name}"
               f"{current}{err} -- the spool is likely tangled or the path "
               f"jammed. Clear the snag.\nAMS said: {_fault_reason(text)}")
        self._raise_ams_fault(lane, msg, gcmd=gcmd)

    def _run_stall_checks(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Run both stall detectors against the tool-loaded lane, raising at most once per stall.

        :param lane: The lane threaded to the toolhead from this unit
        :param gcmd: command context a pause runs through
        """
        if self._load_in_progress:
            return
        # The unit stalls once a run-out leftover leaves its feeder.
        if (self._follow_fault_hold
            or self._bay_ran_out(lane)
            or self._refilled_behind_tail(lane)):
            self._fault_seen = self._bridge.last_fault(unit=self.ams_index)[0]
            if self._unit_state(self._bridge.latest_status()) == self.AMS_STATE_STALLED:
                self._stalled_seen = True
            return
        if self._check_unit_stalled(lane, gcmd):
            return
        if self._check_lite_clog(lane, gcmd):
            return
        if self._check_feed_stopped(lane, gcmd):
            return
        self._check_ams_fault(lane, gcmd)

    def _check_lite_clog(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Pause a print whose AMS Lite filament has stopped moving.

        :param lane: The lane threaded to the toolhead from this unit
        :param gcmd: command context the pause runs through
        :return bool: True if a fault was raised
        """
        if (not self.fault_detect
            or not self._is_lite()):
            return False
        now = self.reactor.monotonic()
        last_t = self._clog_t
        self._clog_t = now
        pos = e = None
        if (self.afc.function.in_print()
            and self.afc.function.get_current_extruder() == lane.extruder_obj.th_extruder_name):
            e = self.afc.toolhead.get_position()[3]
            pos = self._feed_odom_mm(lane)
        base = self._clog_base
        if (pos is None
            or base is None
            or last_t is None
            or now - last_t > LITE_CLOG_GAP_S
            or abs(pos - base[1]) >= LITE_ODOM_STEP_MM / 2):
            self._clog_base = (e, pos) if pos is not None else None
            return False
        pushed = e - base[0]
        if pushed < LITE_CLOG_MM:
            return False
        self._clog_base = None
        msg = (f"{self.name}: {lane.name} has stopped moving: the "
               f"extruder pushed {pushed:.0f}mm, but the AMS Lite's odometer "
               f"saw no filament leave the tray. The nozzle may be clogged, "
               f"the extruder gears slipping, or the spool snagged. Clear it.")
        self._raise_ams_fault(lane, msg, gcmd=gcmd)
        return True

    def _check_feed_stopped(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Pause a print whose filament from a boxed unit has stopped moving.

        :param lane: The lane threaded to the toolhead from this unit
        :param gcmd: command context the pause runs through
        :return bool: True if a fault was raised
        """
        if (not self.fault_detect
            or self._is_lite()):
            return False
        now = self.reactor.monotonic()
        last_t = self._feed_stop_t
        self._feed_stop_t = now
        e = fps = odom = None
        if (self._following_lane is lane
            and self.afc.function.is_printing()
            and not self.afc.function.is_paused()
            and self.afc.function.get_current_extruder() == lane.extruder_obj.th_extruder_name):
            fps = self.fps_buffer_value()
            odom = self._odom_now_mm()
            e = self.afc.toolhead.get_position()[3]
        base = self._feed_stop_base
        if (fps is None
            or base is None
            or base[0] is not lane
            or last_t is None
            or now - last_t > LITE_CLOG_GAP_S):
            self._feed_stop_base = (lane, e, fps, fps, odom) if fps is not None else None
            return False
        _lane, e0, lo, hi, odom0 = base
        lo, hi = min(lo, fps), max(hi, fps)
        if (hi - lo >= FEED_STOP_SWING
            or (odom is not None
                and odom0 is not None
                and abs(odom - odom0) >= LITE_ODOM_STEP_MM)):
            self._feed_stop_base = (lane, e, fps, fps, odom)
            return False
        self._feed_stop_base = (lane, e0, lo, hi, odom0)
        pushed = e - e0
        if pushed < FEED_STOP_MM:
            return False
        self._feed_stop_base = None
        msg = (f"{self.name}: {lane.name} is not feeding: the "
               f"extruder pushed {pushed:.0f}mm, but the AMS buffer never "
               f"moved (a printing extruder drains it every ~20mm). The "
               f"filament may not have reached the extruder gears, the gears "
               f"may be slipping, or the nozzle may be clogged. Clear it.")
        self._raise_ams_fault(lane, msg, gcmd=gcmd)
        return True

    def _may_follow(self, lane: Any) -> bool:
        """
        Whether the assist may push the filament of a lane in a toolhead.

        :param lane: the lane, loaded from this unit
        :return bool: False for a lane in error, one that ran out and has nothing left to push, and
        one with a new spool behind its tail, once the tail's end left the bay
        """
        if (lane.status == AFCLaneState.ERROR
            and not (lane.name in self._tails
                     and self._bay_ran_out(lane))):
            # The assist would push half-retracted filament forward again. A tail that was not
            # purged is pushed on, or its end stays held in the feeder.
            return False
        return (lane is not self._runout_cleared
                and (lane.name in self._tail_refilled
                     or not self._refilled_behind_tail(lane)))

    def _auto_arm(self, eventtime: float, lane: Any, gcmd: AFCGcmd) -> Any:
        """
        Keep the follower engaged on this unit's tool-loaded lane.

        :param eventtime: Reactor event time
        :param lane: The lane currently followed, or None
        :param gcmd: command context the lane select runs through
        :return Any: the lane followed after this tick, or None
        """
        # Never short-circuited: this call also releases the hold once the print resumes.
        fault_hold = self._fault_hold_active()
        if eventtime < self._pullin_until:
            # The pull-in took the unit out of mode:4 and puts it back itself.
            return lane
        # Engaged while a lane on this unit is threaded.
        if (self.follow_when_loaded
            and not fault_hold
            and not self._follow_manual_off
            and not self._unload_in_progress):
            loaded = self._tool_loaded_lane()
            cleared = self._runout_cleared
            if (cleared is not None
                and not self._bay_ran_out(cleared)):
                self._runout_cleared = None
            if (loaded is not None
                and not self._may_follow(loaded)):
                loaded = None
            if loaded is not None:
                if lane is not loaded:
                    self._engage_follower(loaded, gcmd)  # (re)engage mode:4.
                    lane = self._following_lane
                elif self._in_idle_toolhead(loaded):
                    # Held as it is: the extruder position read below is the active toolhead's.
                    self._follow_last_e = None
                else:
                    # Re-assert mode:4 if the AMS dropped to 0, only when the extruder asked for
                    # filament within follow_rearm_window.
                    e_now = self.afc.toolhead.get_position()[3]
                    if self._follow_last_e is None:
                        self._follow_last_e = e_now
                    elif e_now - self._follow_last_e >= self.follow_min_extrude:
                        self._follow_last_demand = eventtime
                        self._follow_last_e = e_now
                    elif e_now < self._follow_last_e:
                        self._follow_last_e = e_now  # retract or reset
                    st = self._bridge.latest_status()
                    fstate = st.get("fstate") if st is not None else None
                    wants = (eventtime - self._follow_last_demand
                             <= self.follow_rearm_window)
                    overfed = self._overfeed_lane is loaded
                    if (overfed
                        and self._overfeed_active()):
                        pass  # parked; ignores commands until then
                    elif (overfed
                          and wants):
                        # Recovered from an assist timeout: the full engage, whatever its mode says.
                        self._overfeed_lane = None
                        self._follow_reassert_last = eventtime
                        self._fault_quiet_until = (time.monotonic()
                                                   + self.FAULT_QUIET_S)
                        self._engage_follower(loaded, gcmd)
                    elif (fstate == AMS_MODE_IDLE
                          and wants
                          and eventtime - self._follow_reassert_last >= 2.0):
                        self._follow_reassert_last = eventtime
                        self.set_feed_assist(loaded, True)
            elif (lane is not None
                  and lane is self._runout_drain):
                pass  # pushing a leftover out
            elif lane is not None:
                # Logged at most every 5 s, as a flickering _tool_loaded_lane() cycles here.
                if (eventtime - self._follow_standdown_log >= 5.0):
                    self._follow_standdown_log = eventtime
                    self.logger.debug(f"{self.name}: standing the follower down "
                                      f"for {lane.name}: no lane of this unit "
                                      f"is in a toolhead (afc.current="
                                      f"{self.afc.current}).")
                self.set_feed_assist(lane, False)
                lane = self._following_lane
        return lane

    def _detector_tick(self, eventtime: float) -> float:
        """
        Periodic link-loss and stall check for a unit claimed live from the pool.

        :param eventtime: Reactor event time
        :return float: next fire time
        """
        if (self._bridge is None
            or self.pool):
            return eventtime + self.follow_poll_interval
        self._guarded("the link check", self._check_link_loss, "callback")
        self._guarded("the staging check", self._check_staging, eventtime)
        self._guarded("the tail check", self._check_tail, eventtime, "callback")
        # It also releases the hold on resume.
        if (self._loaded_restore_done
            and self._id_resolved):
            self._guarded("following the loaded lane", self._auto_arm, eventtime,
                          self._following_lane, "callback")
        else:
            self._guarded("the fault hold", self._fault_hold_active)
        watch = self._tool_loaded_lane()
        if watch is not None:
            self._guarded("the stall check", self._run_stall_checks, watch, "callback")
        return eventtime + self.follow_poll_interval

    def _follow_tick(self, eventtime: float) -> float:
        """
        Periodic follower tick.

        :param eventtime: Reactor event time
        :return float: next fire time
        """
        if self._bridge is None:
            return eventtime + self.follow_poll_interval
        self._guarded("the chain index check", self._check_chain_resolve, eventtime)
        # With frames stopped, the extruder pulls against an undriven AMS and grinds the filament.
        self._guarded("the link check", self._check_link_loss, "callback")
        self._guarded("the staging check", self._check_staging, eventtime)
        self._guarded("the tail check", self._check_tail, eventtime, "callback")
        # A load starting during a dry needs the follower, and the firmware does not hold it off.
        lane = self._guarded("following the loaded lane", self._auto_arm, eventtime,
                             self._following_lane, "callback")
        # ENABLE=0 clears _following_lane, and running without assist is when the buffer starves.
        watch = lane if lane is not None else self._tool_loaded_lane()
        if watch is not None:
            self._guarded("the stall check", self._run_stall_checks, watch, "callback")
        if lane is not None:
            # Off by default; emitted only when buff/fstate/online change.
            dbg = self.follow_debug_interval
            if (dbg > 0.0
                and eventtime - self._follow_last_log >= dbg):
                st = self._bridge.latest_status()
                if st is not None:
                    vals = (st.get("buff"), st.get("fstate"), st.get("online"))
                    if vals != self._follow_last_dbg:
                        self._follow_last_log = eventtime
                        self._follow_last_dbg = vals
                        self.logger.debug(f"{self.name}: follow {lane.name} "
                                          f"buff={vals[0]} fstate={vals[1]} online={vals[2]}")
            # No keep-alive: the assist arm sustains the op-04 hold until an explicit assist-off.
        return eventtime + self.follow_poll_interval

    def stop(self) -> bool:
        """
        Abort any in-flight AMS motion (all slots on this bridge).

        :return bool: True if the command was issued
        """
        if self._bridge is None:
            return False
        self._bridge.send({"cmd": "stop"})
        return True

    def relink(self) -> bool:
        """
        Force a firmware relink / error-recovery reset of the AMS chain: a deregister sweep followed
        by a fresh online-detect + re-registration.

        :return bool: True if the command was issued
        """
        # Its own name, as the unit can be released before the callback runs.
        bridge = self._bridge
        if bridge is None:
            return False
        bridge.send({"cmd": "relink"})
        self.afc.reactor.register_callback(lambda et: bridge.replay_reconnect_listeners(),
                                           self.afc.reactor.monotonic() + RELINK_SETTLE_S)
        return True

    def _lite_release(self) -> bool:
        """
        Let an AMS Lite go: idle, no tray held (01/FF/00).

        :return bool: True if the command was issued
        """
        if self._bridge is None:
            return False
        self._bridge.send({"cmd": "litecmd", "m": 1, "t": 255, "x": 0})
        return True

    def rehome(self) -> bool:
        """
        Run the AMS re-home motion only (mode 0F/0E, ~3s), the printer's "Retry" reset that clears a
        stuck/errored load (state:7) WITHOUT deregistering the chain, so a load can be re-attempted
        immediately.

        :return bool: True if the command was issued
        """
        if self._bridge is None:
            return False
        self._bridge.send({"cmd": "rehome", "unit": int(self.ams_index)})
        return True

    def scan(self, lane_or_slot: Any = None) -> bool:
        """
        Trigger an RFID/tag re-scan, optionally for one lane's slot.

        :param lane_or_slot: A lane object, a 0-based slot index, or None to scan every slot on this
        unit
        :return bool: True if the command was issued
        """
        if self._bridge is None:
            return False
        # The AMS HT's filament-info read must target 0x1800.
        cmd: Dict[str, Any] = {"cmd": "scan", "unit": self.ams_index, "addr": self.dry_dev_addr}
        slot: Optional[int]
        if isinstance(lane_or_slot, int):
            slot = lane_or_slot
        elif lane_or_slot is not None:
            slot = self._slot_of(lane_or_slot)
        else:
            slot = None
        if slot is not None:
            cmd["slot"] = slot
        self._bridge.send(cmd)
        return True

    # Mode 09->07 "STEP7:finish" as (mode, motion) pairs, sent to this unit and the lane's tray.
    _FINISH_STEPS = (
        (0x09, 0xA5),  # mode 09 feeder->hub handoff
        (0x07, 0x00),  # mode 07 gate
        (0x07, 0x7F),  # mode 07 finish
    )

    #: What ends a BMCU's feed: it takes the 07/00 stop only after the 09 handoff. Each goes out
    #: twice, since a frame can be lost on a busy bus.
    _END_FEED_STEPS = ((0x09, 0xA5), (0x09, 0xA5), (0x07, 0x00), (0x07, 0x00))

    @staticmethod
    def _finish_frame(unit_id: int, slot: int, mode: int, motion: int) -> str:
        """
        One op-03 motion frame of the finish, CRC included.

        :param unit_id: the unit's bus id (mc_id_for_index)
        :param slot: the tray it names
        :param mode: the frame's mode byte
        :param motion: the frame's motion byte
        :return str: the whole frame in hex, as the bridge's raw command takes it
        """
        head = bytes((0x3D, 0xC5, 0x0C))
        frame = head + bytes((crc8(head), 0x03, unit_id & 0xFF, mode, slot & 0xFF, motion, 0x02))
        return (frame + crc16(frame).to_bytes(2, "little")).hex().upper()

    def bridge_finish(self, lane: Any = None) -> bool:
        """
        Signal the AMS that the load is complete (mode-07 "STEP7:finish").

        A unit only takes frames that name its own number, so the finish is addressed to this
        unit and to the lane's tray (tray 0 when no lane is given).

        :param lane: The lane that was loaded
        :return bool: True if the frames were issued
        """
        if self._bridge is None:
            return False
        if self._is_lite():
            # The AMS Lite's finish is the hold the sensor stop already left it in.
            return True
        if self._arrival_driving:
            # The bridge's own arrival window sends the printer's 09 -> 07 handoff.
            return True
        slot = self._slot_of(lane) if lane is not None else None
        steps: Tuple[Tuple[int, int], ...] = self._FINISH_STEPS
        if self._is_bmcu():
            # Its feed has to end first, or it goes on pushing at the extruder gears.
            steps = self._END_FEED_STEPS + steps[-1:]
        self._send_motions(slot or 0, steps)
        return True

    def _send_motions(self, slot: int, steps: Tuple[Tuple[int, int], ...]) -> None:
        """
        Send op-03 motion frames to this unit, in order.

        :param slot: the tray they name
        :param steps: (mode, motion) pairs
        """
        unit_id = mc_id_for_index(self.ams_index)
        for mode, motion in steps:
            hexf = self._finish_frame(unit_id, slot, mode, motion)
            self._bridge.send({"cmd": "raw", "hex": hexf})

    def _stop_feed(self, lane: Any) -> None:
        """
        Stop a lane's feed. A BMCU goes on pushing after the stop every other unit takes, so it is
        also handed the frames that end its feed.

        :param lane: the lane being fed
        """
        self.stop()
        slot = self._slot_of(lane)
        if (self._bridge is not None
            and slot is not None
            and self._is_bmcu()):
            self._send_motions(slot, self._END_FEED_STEPS)

    def _feed_must_end(self, lane: Any) -> bool:
        """
        Whether a feed that is running can reach nothing any more: the printer has shut down, or
        the link to the BridgeBox has been down for more than `LINK_DOWN_GRACE_S`, which drops
        whatever it is sent. Warns when one has.

        :param lane: the lane being fed
        :return bool: True when the feed has to end
        """
        if self.printer.is_shutdown():
            self.logger.warning(f"{self.name}: the printer has shut down, so {lane.name} is not "
                                f"fed any further. Restart Klipper before the next try.")
            return True
        since = self._bridge.down_since() if self._bridge is not None else None
        if since is None:
            return False
        down = time.monotonic() - since
        if down <= LINK_DOWN_GRACE_S:
            return False
        self.logger.warning(f"{self.name}: the BridgeBox has been out of reach for {down:.0f}s, "
                            f"so {lane.name} is not fed any further. Check its power, and its "
                            f"cable or WiFi, before the next try.")
        return True

    def _reel_back_bmcu(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Pull a BMCU's lane back as far as its failed load or another feed took it, so it is staged
        where that found it. The pull back also puts the BMCU back to idle: once its feed has ended
        it holds the lane as loaded, and feeds whatever is put in.

        :param lane: the lane that was fed
        :param gcmd: command context the lane select runs through
        :return bool: True when the filament is back where the feed started
        """
        self._bmcu_reeled = True
        if self._bridge is None:
            return False
        fed = self._load_fed_mm(lane) or 0.0
        want = max(fed, float(PULL_BACK_MM[0]))
        self._stop_feed(lane)
        home = self._pull_home(lane)
        if home is not None:
            return home
        pulled = self._set_pull_back(want)
        back: Optional[float]
        if pulled is None:
            back = self._pull_back_in_steps(lane, want, gcmd)
            self.stop()
            # It stops where one more of its own pull backs would be too far.
            return back >= want / 2
        else:
            self.retract(lane, want)
            back = self._wait_bmcu_pull_back(lane, pulled / PULL_BACK_MMPS + PULL_BACK_MARGIN_S)
        self.stop()
        return (back is not None
                and back >= BMCU_PULL_SHARE * want)

    # Stepperless drive (AFC_lane.move_to)

    def lane_move(self, lane: Any, distance: float, speed_mode: Any = None) -> bool:
        """
        Firmware-driven lane move for a stepperless lane. Returns once a forward one was stopped,
        and once a BMCU has ended a backward one.

        :param lane: The lane to move
        :param distance: Signed distance in mm (>0 feed, <0 retract)
        :param speed_mode: AFC SpeedMode (unused; the AMS uses its own rate)
        :return bool: True if the command was issued, for a BMCU's lane moved back only once it is
        there
        """
        slot = self._slot_of(lane)
        if (slot is None
            or self._bridge is None
            or not distance):
            return False
        # The BridgeBox takes whole mm, and a move of none runs until it is stopped.
        mm = max(abs(distance), 1.0)
        # A spool that just went in is still on its way to where a BMCU stages it.
        self._wait_staged(lane)
        bmcu = self._is_bmcu()
        if distance < 0:
            return self._bmcu_move_back(lane, slot, mm) if bmcu else self.retract(lane, mm)
        sure = slot not in self._bmcu_unsure
        if bmcu:
            # Until it is known how far it went.
            self._bmcu_unsure.add(slot)
        fed = self._feed_mm(lane, mm)
        if (bmcu
            and sure
            and fed is not None):
            self._bmcu_moved(slot, fed)
            self._bmcu_unsure.discard(slot)
        return True

    def _bmcu_move_back(self, lane: Any, slot: int, mm: float) -> bool:
        """
        Pull a BMCU's lane back a length, at the most to its home.

        :param lane: the lane to pull back
        :param slot: the lane's slot, 0-based
        :param mm: how far to pull it back, in mm; it goes no less than a BMCU can pull back
        :return bool: True once it is that far back, or home
        """
        held = _lane_in_toolhead(self)
        why = ""
        if held is not None:
            # The BMCU would pull that one back, against the extruder gears.
            why = f"{held.name} is in the toolhead. Unload {held.name} first."
        elif not pulls_home(self.fw_version, self.fw_model):
            # Any other pulls back a length of its own.
            why = "that needs BMCU firmware 11.00.00.04 or later."
        elif (self._presence_ok
              and not self._slots[slot].get("present")):
            why = "its bay is empty."
        if why:
            self.logger.warning(f"{self.name}: {lane.name} was not moved back, because {why}")
            return False
        least = float(PULL_BACK_MM[0])
        if mm < least:
            self.logger.info(f"{self.name}: a BMCU pulls back {least:.0f}mm at the least, so "
                             f"{lane.name} goes back that far")
            mm = least
        sure = slot not in self._bmcu_unsure
        parked = self._bmcu_parked.get(slot)
        self._unload_in_progress = True
        try:
            done = self._pull_home(lane, mm, take_out=True, select=True)
        finally:
            self._unload_in_progress = False
        if (done
            and slot not in self._bmcu_parked):
            # It came home, and is staged there again.
            return True
        back = self._bmcu_parked.pop(slot, 0.0)
        if parked is not None:
            self._bmcu_parked[slot] = parked
        if not (done
                and sure):
            self._bmcu_unsure.add(slot)
        if not done:
            self.logger.warning(f"{self.name}: the BMCU did not pull {lane.name} back "
                                f"{mm:.0f}mm. Check its cable and that its filament is free, then "
                                f"try again.")
            return False
        self._bmcu_moved(slot, -back)
        return True

    #: The longest the BridgeBox keeps one feed up, and how long a unit gets to report its odometer
    #: before a move goes by time instead, in seconds.
    FEED_MAX_S = 60.0
    FEED_ODOM_WAIT_S = 1.0

    def _feed_mm(self, lane: Any, mm: float) -> Optional[float]:
        """
        Feed a lane a length and stop it there, by its unit's odometer, or by time when the unit
        reports none. The BridgeBox itself ends a feed only some seconds after its length.

        :param lane: the lane to feed
        :param mm: the length in mm, 1 or more
        :return Optional[float]: how far the odometer counted it in mm, None when it reads none
        """
        reactor = self.afc.reactor
        held = self._feed_odom_mm(lane)
        start: Optional[float] = None
        fed: Optional[float] = None
        by_time = max(mm / (LITE_MMPS if self._is_lite() else DEADLINE_MMPS),
                      self.FEED_ODOM_WAIT_S)
        longest = min(2 * mm / NOMINAL_MMPS + 5.0, self.FEED_MAX_S)
        self._load_in_progress = True
        try:
            self.feed(lane, mm)
            began = now = reactor.monotonic()
            while (now - began < longest
                   and not self._feed_must_end(lane)):
                reactor.pause(now + 0.05)
                now = reactor.monotonic()
                pos = self._feed_odom_mm(lane)
                if pos is None:
                    if now - began >= by_time:
                        break
                elif (start is not None
                      or pos != held):
                    # Until the unit answers this feed, the reading is of the lane it moved last.
                    start = pos if start is None else min(start, pos)
                    fed = pos - start
                    if fed >= mm:
                        break
        finally:
            try:
                self._stop_feed(lane)
            finally:
                self._load_in_progress = False
        counted = "no move" if fed is None else f"{fed:.0f}mm"
        self.logger.debug(f"{self.name}: {lane.name} fed for {now - began:.1f}s to move "
                          f"{mm:.0f}mm; its odometer showed {counted}")
        return fed

    def _wait_move(self, mm: float, mmps: Optional[float] = None, fault_mark: Optional[int] = None,
                   accept_switch_finish: bool = False,
                   accept_tray_release: Optional[int] = None,
                   max_s: float = MOVE_DEADLINE_MAX_S) -> bool:
        """
        Wait for a bridge move to finish, preferring the AMS's own report.

        :param mm: Distance commanded in mm
        :param mmps: Commanded speed in mm/s
        :param fault_mark: A sequence from _ams_fault_seq taken before the move
        :param accept_switch_finish: Also end the wait on the unit's state-switch report (a
        retract's own completion) made after the wait began
        :param accept_tray_release: The AMS slot this move is retracting. The unit letting go of
        that tray ends the wait, as narrated or, from a unit that does not narrate it, as its status
        frame shows it: no tray selected, the bay still and its hub clear
        :param max_s: the longest the wait may run, in seconds
        :return bool: True if the AMS reported a successful completion; False if it reported a stall
        or nothing arrived before the timeout
        """
        speed = DEADLINE_MMPS if mmps is None else clamp_speed(mmps, MAX_MMPS)
        duration = (abs(mm) / speed) if speed > 0 else 0.0
        # The estimate is a lower bound on how long the AMS may take.
        deadline_s = min(duration * 2.0 + 5.0, max_s)
        bridge = self._bridge
        start_seq = bridge.last_finish(self.ams_index)[0] if bridge is not None else 0
        # So a previous load's switch cannot end this wait.
        start_switch = 0
        if (accept_switch_finish
            and bridge is not None):
            start_switch = bridge.last_switch_finish(self.ams_index)[0]
        # With the tray-index check, an operator handling spools cannot end an unload.
        start_tray = 0
        if (accept_tray_release is not None
            and bridge is not None):
            start_tray = bridge.last_tray_release(self.ams_index)[0]
        reactor = self.afc.reactor
        # A unit that does not narrate its tray reports the release in its status frame. Armed once
        # that frame shows the bay's hub holding the filament this move reels back.
        status_armed = False
        began = reactor.monotonic()
        # Narration alone reports success.
        try:
            while reactor.monotonic() < began + deadline_s:
                if bridge is not None:
                    seq, ok, text = bridge.last_finish(self.ams_index)
                    if seq > start_seq:
                        # Which signal ended the wait.
                        self.logger.debug(f"{self.name}: move ended on NARRATION after "
                                          f"{reactor.monotonic() - began:.1f}s (ok={ok}): "
                                          f"{text[:70]}")
                        return ok
                    # A latched unit reports no completion, so this ends the wait.
                    if (fault_mark is not None
                        and self._ams_fault_since(fault_mark, consume=False)):
                        self.logger.debug(f"{self.name}: move ended on a FAULT after "
                                          f"{reactor.monotonic() - began:.1f}s")
                        return False
                if (accept_switch_finish
                    and bridge is not None):
                    sw_seq, sw_text = bridge.last_switch_finish(self.ams_index)
                    if sw_seq > start_switch:
                        self.logger.debug(f"{self.name}: move ended on the STATE SWITCH after "
                                          f"{reactor.monotonic() - began:.1f}s -- "
                                          f"{sw_text.strip()[:80]}")
                        return True
                if (accept_tray_release is not None
                    and bridge is not None):
                    tr_seq, tr_from = bridge.last_tray_release(self.ams_index)
                    # A release of another tray is the operator, not this reel.
                    if (tr_seq > start_tray
                        and tr_from == accept_tray_release):
                        self.logger.debug(f"{self.name}: move ended on the TRAY RELEASE after "
                                          f"{reactor.monotonic() - began:.1f}s -- tray "
                                          f"{tr_from} -> none")
                        return True
                if (accept_tray_release is not None
                    and bridge is not None
                    and not bridge.narrates_tray(self.ams_index)):
                    sel, state, hub = self._status_bay(accept_tray_release)
                    if hub is None:
                        pass  # no reading of the bay yet
                    elif hub > self._hub_empty_max():
                        status_armed = True
                    elif (status_armed
                          and sel == TRAY_NONE
                          and state != "feeding"):
                        self.logger.debug(f"{self.name}: move ended on the STATUS FRAME after "
                                          f"{reactor.monotonic() - began:.1f}s -- tray "
                                          f"{accept_tray_release} -> none, bay {state}, hub clear")
                        return True
                reactor.pause(reactor.monotonic() + 0.1)
        except Exception as e:
            self.logger.error(f"{self.name}: waiting for the move to end failed: {e!r}",
                              traceback=traceback.format_exc())
            return False
        self.logger.debug(f"{self.name}: move ended on the DEADLINE ({deadline_s:.0f}s) -- no "
                          f"signal arrived")
        if accept_tray_release is not None:
            detail = self._deadline_detail(accept_tray_release, began)
            if detail:
                self.logger.debug(f"{self.name}: {detail}")
        return False

    def _status_bay(self, slot: int) -> Tuple[Optional[int], Optional[str], Optional[int]]:
        """
        What the unit's latest status frame says about a bay it is retracting.

        :param slot: the 0-based AMS slot
        :return tuple: (the unit's selected tray, the bay's state, the bay's raw hub reading), each
        None when the frame does not carry it
        """
        latest = (self._bridge.latest_status() if self._bridge else None) or {}
        unit = self._unit_entry(latest)
        sel = unit.get("seltray") if unit is not None else None
        for entry in latest.get("slots") or []:
            if (entry.get("unit", 0) == self.ams_index
                and entry.get("i") == slot):
                info = bridge_slot_to_info(entry)
                return sel, info.get("state"), info.get("hub_raw")
        return sel, None, None

    def _deadline_detail(self, slot: int, since: float) -> str:
        """
        What the unit reported around a retract wait that ran out, for the log.

        :param slot: the 0-based AMS slot that was retracting
        :param since: the reactor time the wait began
        :return str: its status frame's reading and the lines it narrated, or "" with neither
        """
        parts: List[str] = []
        sel, state, hub = self._status_bay(slot)
        if (sel is not None
            or state is not None):
            hub_txt = "?" if hub is None else f"0x{hub:02X}"
            parts.append(f"its status frame shows tray {sel}, bay {state}, hub {hub_txt}")
        said = self._bridge.said_since(since - DEADLINE_REPORT_BACK_S, self.ams_index)
        lines = []
        for text, count in said[-DEADLINE_REPORT_LINES:]:
            repeat = f" (x{count})" if count > 1 else ""
            lines.append(f"{text[:DEADLINE_REPORT_CHARS]}{repeat}")
        if lines:
            parts.append("it said: " + " | ".join(lines))
        return "; ".join(parts)

    def _toolhead_sensor_triggered(self, cur_lane: Any) -> bool:
        """
        Whether the lane's toolhead pre-sensor (or buffer) reports filament.

        :param cur_lane: The lane whose toolhead sensor to read
        :return bool: True when filament is detected at the toolhead
        """
        return bool(cur_lane.get_toolhead_pre_sensor_state())

    def _buffer_gate_reading(self, cur_lane: Any) -> Optional[dict]:
        """
        What the buffer reads when it stands in for the toolhead sensor.

        :param cur_lane: The lane being loaded
        :return dict: fps, smoothed, need and (bambu only) still, or None when the lane's extruder
        has a real toolhead sensor or its buffer gives no level
        """
        buf = cur_lane.buffer_obj
        if (cur_lane.extruder_obj.tool_start != "buffer"
            or not hasattr(buf, "smoothed_fps")):
            return None
        reading = {"fps": buf.fps_value, "smoothed": buf.smoothed_fps,
                   "need": buf._homing_high_point}
        if hasattr(buf, "_odom_still_for"):
            reading["still"] = buf._odom_still_for()
        return reading

    @staticmethod
    def _describe_gate(reading: dict, peak: Optional[float] = None) -> str:
        """
        One phrase for a buffer reading, for the load's log lines.

        :param reading: from _buffer_gate_reading
        :param peak: highest smoothed fps this attempt, when tracked
        :return str: e.g. ``buffer fps 0.62 (smoothed 0.58, peak 0.60, needs 0.90)``
        """
        peak_s = f", peak {peak:.2f}" if peak is not None else ""
        text = (f"buffer fps {reading['fps']:.2f} (smoothed "
                f"{reading['smoothed']:.2f}{peak_s}, needs {reading['need']:.2f})")
        if "still" in reading:
            text += f", odometer still {reading['still']:.1f}s"
        return text

    @staticmethod
    def _buffer_is_toolhead_sensor(cur_lane: Any) -> bool:
        """
        Whether the lane's extruder uses its buffer as the toolhead sensor (``pin_tool_start:
        buffer``).

        :param cur_lane: the lane whose extruder to ask
        :return bool: True for a buffer in place of a toolhead switch
        """
        return cur_lane.extruder_obj.tool_start == "buffer"

    def _unload_left_filament(self, cur_lane: Any) -> bool:
        """
        Whether filament is still in the path after the unload's reel.

        :param cur_lane: the lane being unloaded
        :return bool: True when filament is still at the toolhead or the hub
        """
        by_buffer = afcBambuAMS._buffer_is_toolhead_sensor(cur_lane)
        # A BMCU's buffer reads full through a pull back, whatever is in the path.
        fixed = (by_buffer
                 and self._is_bmcu())
        if (not fixed
            and self._toolhead_sensor_triggered(cur_lane)):
            return True
        if not by_buffer:
            return False
        return not self._wait_hub_clear(cur_lane, quiet=True)

    def _left_filament_at(self, cur_lane: Any) -> str:
        """
        Where an unload found filament left behind, for its messages.

        :param cur_lane: the lane being unloaded
        :return str: "toolhead sensor" or "bay's hub sensor"
        """
        if afcBambuAMS._buffer_is_toolhead_sensor(cur_lane):
            return "bay's hub sensor"
        return "toolhead sensor"

    def _load_ends_at_sensor(self, cur_lane: Any) -> bool:
        """
        Whether a sensor says a load has arrived, or the unit's odometer does by standing still. A
        BMCU answers every feed frame with a fixed buffer value, so its buffer cannot say it.

        :param cur_lane: the lane being loaded
        :return bool: True when a sensor ends the load
        """
        if self._is_bmcu():
            return (cur_lane.extruder_obj.has_toolhead_sensor
                    and not afcBambuAMS._buffer_is_toolhead_sensor(cur_lane))
        return (not self._is_lite()
                or cur_lane.extruder_obj.has_toolhead_sensor)

    def _odom_unit_word(self) -> str:
        """
        What to call a unit whose odometer ends its loads, in messages.

        :return str: "BMCU" or "AMS Lite"
        """
        return "BMCU" if self._is_bmcu() else "AMS Lite"

    def _bmcu_stop_cause(self, cur_lane: Any) -> str:
        """
        The failure text for a BMCU load whose odometer never moved.

        :param cur_lane: the lane that was loading
        :return str: the cause for handle_lane_failure
        """
        return (f"The BMCU's odometer never moved while it fed {cur_lane.name}, so the load "
                f"was stopped.\nEither the filament is stuck at the BMCU, or that lane's "
                f"magnet does not turn with its wheel. {_RETRY_HINT}.")

    def _lite_fault(self) -> Optional[Tuple[int, int]]:
        """
        The fault an AMS Lite reports itself, from its latest status.

        :return tuple: the error bytes, (0, 0) when only the flag says so, or None while it reports
        none
        """
        latest = self._bridge.latest_status() if self._bridge else None
        err = (self._unit_entry(latest) or {}).get("lerr") or (0, 0)
        if (err[0]
            or err[1]
            or self._unit_state(latest) == self.AMS_STATE_STALLED):
            return (err[0], err[1])
        return None

    @staticmethod
    def _lite_fault_words(err: Tuple[int, int]) -> str:
        """
        An AMS Lite fault in words, with its bytes.

        :param err: the error bytes from _lite_fault
        :return str: e.g. ``its feed stalled (error 02 01)``
        """
        what = _LITE_ERRORS.get(tuple(err), "it stopped with a fault")
        if tuple(err) == (0, 0):
            return what
        return f"{what} (error {err[0]:02X} {err[1]:02X})"

    def _lite_stall_cause(self, cur_lane: Any, err: Tuple[int, int], fed: Optional[float],
                          expect_mm: Optional[float], sensor: bool) -> str:
        """
        The failure text for an AMS Lite load the unit stopped itself.

        :param cur_lane: the lane that was loading
        :param err: the unit's error bytes (see _lite_fault)
        :param fed: how far the load had fed, or None
        :param expect_mm: how far it should have fed, or None
        :param sensor: whether the lane has a toolhead sensor
        :return str: the cause for handle_lane_failure
        """
        slot = self._slot_of(cur_lane)
        tray = f" on tray {slot + 1}" if slot is not None else ""
        where = f" {fed:.0f}mm in" if fed is not None else ""
        words = self._lite_fault_words(err)
        stuck = ("The spool may be stuck or tangled, or the filament caught "
                 "on its way to the toolhead. Free it at the AMS Lite.")
        if not sensor:
            short = (f", well short of its {expect_mm:.0f}mm path"
                     if expect_mm is not None else "")
            return (f"The AMS Lite stopped feeding {cur_lane.name}{where}"
                    f"{short}: {words}{tray}.\n{stuck} {_RETRY_HINT}.")
        path = self.afc_bowden_length
        near = (fed is not None
                and path != DEFAULT_BOWDEN_MM
                and fed >= LITE_JAM_SHARE * path)
        hint = ("It stopped about where the toolhead is, so also check that "
                "the toolhead sensor sits before the extruder gears and is "
                "reading." if near else stuck)
        return (f"The AMS Lite stopped feeding {cur_lane.name}{where} before "
                f"the toolhead sensor saw it: {words}{tray}.\n{hint} {_RETRY_HINT}.")

    def _press_again(self, lane: Any, most: float) -> None:
        """
        Have a BMCU feed until its buffer is pressed again after the extruder drew on it, so that
        its odometer tells how much that was. The buffer does not, as it also eases by itself.

        :param lane: the lane the extruder drew on
        :param most: the odometer past which the feed ends in any case, in mm
        """
        pressed = min(max(self._bmcu_end_pct, BMCU_PRESSED_PCT), BMCU_TRY_PCT) - BMCU_AGAIN_PCT
        levels: List[str] = []
        reactor = self.afc.reactor
        end = reactor.monotonic() + BMCU_PRESS_MAX_S
        self.feed(lane, BMCU_PRESS_MAX_MM)
        while reactor.monotonic() < end:
            reactor.pause(reactor.monotonic() + BMCU_STATUS_S)
            told = self._bmcu_lane(lane)
            # An answer that does not say it feeds may be from before the extruder drew.
            if (told is None
                or not told.feeding):
                continue
            levels.append(f"{told.mm}:{told.buffer}")
            if (told.buffer >= pressed
                or told.mm > most):
                break
        self.stop()
        self.bridge_finish(lane)
        self.logger.debug(f"{self.name}: pressed {lane.name} to {pressed}% again; mm:percent "
                          f"{' '.join(levels)}")

    def _odom_grip_check(self, cur_lane: Any, cur_extruder: Any,
                         before: Optional[float]) -> Optional[str]:
        """
        Whether the extruder has hold of a lane's filament, by the unit's odometer. A BMCU that
        tells its lanes first presses its buffer again.

        :param cur_lane: the lane just loaded
        :param cur_extruder: its extruder, for tool_stn
        :param before: the odometer before the advance (_grip_odom_mm)
        :return str: the failure, or None when it gripped, when the advance is too short to tell,
        and when an AMS Lite does not answer
        """
        stn = cur_extruder.tool_stn
        if stn < LITE_GRIP_MIN_STN_MM:
            return None
        # A BMCU that does not answer may have stopped anywhere, so that is no load.
        unsure = (f"The BMCU did not say whether the extruder took {cur_lane.name}."
                  if self._is_bmcu() else None)
        # A miss is followed by a pull back, and the extruder has to be done by then.
        self.afc.toolhead.wait_moves()
        if before is None:
            return unsure
        reactor = self.afc.reactor
        missed = self._splitter_misses(cur_lane) if self._is_bmcu() else ""
        if missed:
            return (f"The BMCU stopped feeding {cur_lane.name}, but {missed} never saw it, so the "
                    f"filament is not at the extruder.")
        need = LITE_GRIP_SHARE * stn
        most: Optional[float] = None
        if self._tells_lanes():
            need = (1 - BMCU_AGAIN_SHARE) * stn
            most = (1 + BMCU_AGAIN_SHARE) * stn
            self._press_again(cur_lane, before + most)
        elif self._bmcu_stop_mm is not None:
            most = stn + BMCU_GRIP_OVER_MM
        need = max(2 * LITE_ODOM_STEP_MM, need)
        deadline = reactor.monotonic() + LITE_GRIP_WAIT_S
        moved: Optional[float] = None
        while True:
            pos = self._grip_odom_mm(cur_lane)
            if pos is not None:
                moved = pos - before
                if (most is not None
                    and moved > most):
                    return (f"The BMCU fed {cur_lane.name} on after it stopped, so the filament "
                            f"was not at the extruder.")
                if moved >= need:
                    if self._is_bmcu():
                        self.logger.debug(f"{self.name}: the extruder took {cur_lane.name}: "
                                          f"{moved:.0f}mm left the BMCU over its {stn:.0f}mm")
                    return None
            now = reactor.monotonic()
            if now >= deadline:
                break
            reactor.pause(now + 0.05)
        if moved is None:
            self.logger.debug(f"{self.name}: no grip check for {cur_lane.name}: "
                              f"the {self._odom_unit_word()}'s odometer stopped reporting")
            return unsure
        return (f"The extruder did not take {cur_lane.name}: it pulled "
                f"{stn:.0f}mm, but the {self._odom_unit_word()}'s odometer saw only "
                f"{max(moved, 0.0):.0f}mm leave the tray, so the filament is "
                f"not in the extruder gears.\nCheck that it reached the "
                f"extruder and that the spool turns freely. {_RETRY_HINT}.")

    def _grip_mark(self) -> Tuple[Optional[float], Optional[int]]:
        """
        Where the buffer sits before the advance, for _boxed_grip_check.

        :return tuple: (buffer reading, refill count), each None if unknown
        """
        return (self.fps_buffer_value(), self._bridge.buff_refill_seq())

    def _boxed_grip_check(self, cur_lane: Any, cur_extruder: Any,
                          mark: Tuple[Optional[float], Optional[int]]) -> Optional[str]:
        """
        Whether the extruder has hold of a boxed unit's filament.

        :param cur_lane: the lane just loaded
        :param cur_extruder: its extruder, for tool_stn
        :param mark: _grip_mark from before the advance
        :return str: the failure, or None when it gripped or cannot be told
        """
        stn = cur_extruder.tool_stn
        fps0, seq0 = mark
        if (not self.fault_detect
            or fps0 is None
            or stn < LITE_GRIP_MIN_STN_MM):
            return None
        reactor = self.afc.reactor
        t0 = reactor.monotonic()
        deadline = t0 + stn / cur_extruder.tool_load_speed + GRIP_WAIT_S
        peak = fps0
        drop = 0.0
        while True:
            seq = self._bridge.buff_refill_seq()
            if (seq0 is not None
                and seq is not None
                and seq != seq0):
                refill = self._bridge.last_buff_refill() or ()
                det = refill[2] if len(refill) > 2 else None
                self.logger.debug(f"{self.name}: the extruder took "
                                  f"{cur_lane.name}: the AMS refilled its buffer"
                                  f"{'' if det is None else f' ({det:.0f}mm)'} "
                                  f"{reactor.monotonic() - t0:.1f}s into the push")
                return None
            fps = self.fps_buffer_value()
            if fps is not None:
                peak = fps if peak is None else max(peak, fps)
                drop = max(drop, peak - fps)
                if drop >= GRIP_DROP:
                    self.logger.debug(f"{self.name}: the extruder took "
                                      f"{cur_lane.name}: the buffer dropped {drop:.2f} from "
                                      f"{peak:.2f} {reactor.monotonic() - t0:.1f}s into the push")
                    return None
            now = reactor.monotonic()
            if now >= deadline:
                break
            reactor.pause(min(now + 0.05, deadline))
        if not self._bridge.is_connected():
            self.logger.debug(f"{self.name}: no grip check for {cur_lane.name}: "
                              f"the link to the BridgeBox is down")
            return None
        return (f"The extruder did not take {cur_lane.name}: it pushed "
                f"{stn:.0f}mm, but the AMS buffer never dropped (it stayed "
                f"near {peak:.2f}), so the filament is not in the extruder gears.")

    def _stopped_behind_tail(self, lane: Any, extruder: Any) -> bool:
        """
        Whether a load that just arrived stopped at the end of a tail, short of the extruder.

        :param lane: the lane being loaded
        :param extruder: its extruder
        :return bool: True when a tail was left in the path and the lane was not fed all of it,
        False when that cannot be told, as the extruder would hold on to a lane it does have
        """
        if extruder.name not in self._tail_ends:
            return False
        path = self._tail_path(lane)
        if self._is_bmcu():
            fed = self._load_fed_mm(lane)
            out = self._bmcu_load_out
            fed = None if fed is None or out is None else fed + out
        else:
            # The start it is measured from is where the last load ended, not this feed's.
            fed = self._measure_path_from_odom()
        return (path is not None
                and fed is not None
                and path - fed > PATH_ADOPT_TOLERANCE_MM)

    def _grip_let_go(self, extruder: Any) -> None:
        """
        Turn the extruder back so that it lets go of a lane it only just has. The end of a tail
        stays where it is, since pulling its melted tip out of the hotend can clog it.

        :param extruder: the lane's extruder
        """
        if not self._behind_tail:
            self.afc.move_e_pos(-GRIP_BACK_MM, extruder.tool_unload_speed, "grip back off",
                                wait_tool=False)

    def _grip_back_off(self, cur_lane: Any, cur_extruder: Any, gcmd: AFCGcmd) -> None:
        """
        Pull a lane the extruder did not take back by GRIP_BACK_MM.

        :param cur_lane: the lane to back off
        :param cur_extruder: its extruder
        :param gcmd: command context the lane select runs through
        """
        afc = self.afc
        reactor = afc.reactor
        cur_lane.disable_buffer()
        self.set_feed_assist(cur_lane, False)
        self.stop()
        if self._is_bmcu():
            # A BMCU still in its feed ignores a pull back.
            self.bridge_finish(cur_lane)
        self._clear_latched_error(cur_lane, "the grip retry")
        self._set_pull_back(GRIP_BACK_MM)
        start = self._feed_odom_mm(cur_lane)
        # Queued first so the two overlap.
        self._grip_let_go(cur_extruder)
        self.select_lane(cur_lane, gcmd=gcmd)
        self.retract(cur_lane, GRIP_BACK_MM)
        deadline = reactor.monotonic() + 2 * GRIP_BACK_MM / NOMINAL_MMPS
        while True:
            now = reactor.monotonic()
            pos = self._feed_odom_mm(cur_lane)
            if (now >= deadline
                or (start is not None
                    and pos is not None
                    and abs(pos - start) >= GRIP_BACK_MM)):
                break
            reactor.pause(min(now + 0.05, deadline))
        self.stop()
        afc.toolhead.wait_moves()

    def _grip_reel_back(self, cur_lane: Any, cur_extruder: Any, gcmd: AFCGcmd) -> bool:
        """
        Reel a lane the extruder never took all the way back into its bay.

        :param cur_lane: the lane the load gave up on
        :param cur_extruder: its extruder
        :param gcmd: command context the eject runs through
        :return bool: True if the AMS reported the reel-back complete
        """
        cur_lane.disable_buffer()
        self.set_feed_assist(cur_lane, False)
        if self._is_bmcu():
            # A BMCU still in its feed ignores a pull back.
            self._stop_feed(cur_lane)
        self._clear_latched_error(cur_lane, "the reel-back")
        self._grip_let_go(cur_extruder)
        try:
            if self._is_bmcu():
                return self._reel_back_bmcu(cur_lane, gcmd)
            return self.eject_lane(cur_lane, gcmd)
        except Exception as e:
            self.logger.warning(f"{self.name}: reel-back of {cur_lane.name} did not "
                                f"complete: {e}")
            self.logger.debug(f"{self.name}: the reel-back of {cur_lane.name}",
                              traceback=traceback.format_exc())
            return False
        finally:
            self.afc.toolhead.wait_moves()

    def _grip_refeed(self, cur_lane: Any, cur_extruder: Any, feed_dist: float,
                     timeout: float, gcmd: AFCGcmd,
                     limit_mm: Optional[float] = None,
                     expect_mm: Optional[float] = None) -> Tuple[bool, Any]:
        """
        Back a lane off the gears and hand it to the extruder again.

        :param cur_lane: the lane the extruder did not take
        :param cur_extruder: its extruder
        :param feed_dist: how far the feed may run
        :param timeout: how long the feed may take to reach the sensor
        :param gcmd: command context the lane select runs through
        :param limit_mm: how far the whole load may feed, or None for no limit
        :param expect_mm: how far the whole load should feed, or None when that is not known
        :return tuple: whether the feed arrived, and the _grip_mark taken before the new advance
        (the odometer where that ends the load)
        """
        self._grip_back_off(cur_lane, cur_extruder, gcmd)
        self._load_full_path = False
        self._load_retried = True
        self.feed(cur_lane, feed_dist)
        if not self._feed_until_sensor(cur_lane, timeout, limit_mm, expect_mm):
            self._stop_feed(cur_lane)
            return False, None
        if not self._is_bmcu():
            self.bridge_finish(cur_lane)
        mark: Any = (self._grip_mark() if self._load_ends_at_sensor(cur_lane)
                     else self._grip_odom_mm(cur_lane))
        self._advance_into_extruder(cur_lane, cur_extruder)
        return True, mark

    def _ams_fault_seq(self) -> int:
        """
        This unit's current fault sequence, without consuming it.

        :return int: the current sequence, or 0 with no bridge
        """
        return self._bridge.last_fault(self.ams_index)[0] if self._bridge is not None else 0

    def _tray_release_seq(self) -> int:
        """
        This unit's tray-release sequence, to mark before a retract.

        :return int: the current sequence, or 0 with no bridge
        """
        return self._bridge.last_tray_release(self.ams_index)[0] if self._bridge is not None else 0

    def _tray_released_since(self, mark: int, lane: Any) -> bool:
        """
        Whether the unit has released the lane's tray since ``mark``.

        :param mark: a sequence from _tray_release_seq
        :param lane: the lane whose tray was retracting
        :return bool: True if that tray was released after the mark
        """
        if self._bridge is None:
            return False
        seq, tray = self._bridge.last_tray_release(self.ams_index)
        slot = self._slot_of(lane)
        return (slot is not None
                and seq > mark
                and tray == slot)

    def _ams_fault_since(self, mark: int, consume: bool = True) -> Optional[str]:
        """
        The AMS's own words for a real fault raised since ``mark``.

        :param mark: A sequence from _ams_fault_seq taken before the move
        :param consume: Whether to mark the fault seen (default True)
        :return str: the unit's own text, or None if nothing real is new
        """
        if self._bridge is None:
            return None
        seq, text, _amps = self._bridge.last_fault(self.ams_index)
        if (not seq
            or seq == mark
            or not text):
            return None
        low = text.lower()
        if ("stall exit" in low
            or "calib" in low):
            return None
        if consume:
            self._fault_seen = seq
        return text.strip()

    def _ams_declared_fault(self) -> bool:
        """
        Whether the AMS has reported a new fault since the last check.

        :return bool: True on a fault not yet seen
        """
        text = self._ams_fault_since(self._fault_seen)
        if text is None:
            return False
        self._declared_fault_text = text
        return True

    def _past_gears(self, level: int, fed: Optional[float], free_mm: float,
                    hard_mm: Optional[float], expect_mm: Optional[float]) -> Optional[float]:
        """
        How far a BMCU's feed has gone on since its filament seems to have reached the extruder
        gears, with its buffer not full yet. The extruder then tries to take it. One that missed it
        tries again as soon as the buffer is pressed hard again, since feeding on would grind the
        filament at its gears. After that it does not try before BMCU_PAST_MM more, which gets
        longer with each try up to where the path ends.

        :param level: how far its buffer is pressed, in percent
        :param fed: how far the load has fed, in mm
        :param free_mm: how far it had fed when its buffer was last not pressed
        :param hard_mm: how far it had fed when its buffer got to BMCU_SLIP_PCT, None below that
        :param expect_mm: how far the whole load should feed, in mm
        :return float: how far, in mm, or None to feed on
        """
        tried = self._bmcu_tried
        if (tried is None
            or fed is None
            or expect_mm is None):
            return None
        past = fed - max(free_mm, expect_mm)
        known = self.afc_bowden_length != DEFAULT_BOWDEN_MM
        missed = self._bmcu_missed()
        held = 0.0 if hard_mm is None else fed - hard_mm
        there = (known
                 and hard_mm is not None
                 and (level >= BMCU_TRY_PCT
                      or held >= BMCU_SLIP_MM
                      or bool(missed))
                 and fed >= LITE_JAM_SHARE * expect_mm)
        if there:
            past = min(held, BMCU_SLIP_MM)
        elif past < BMCU_PAST_MM:
            return None
        # Tries that drag alone brought about hold up none with the buffer pressed hard, and the
        # second one of those comes at once.
        before = missed if there else [mm for mm, _ in tried]
        waits = len(before) - (1 if there else 0)
        if waits > 0:
            due = max(before) + BMCU_PAST_MM * BMCU_PAST_TIMES ** (waits - 1)
            if (known
                and missed):
                due = min(due, max(max(before) + BMCU_PAST_MM, expect_mm))
            if fed < due:
                return None
        tried.append((fed, level))
        return past

    def _bmcu_missed(self) -> List[float]:
        """
        Where the extruder missed a BMCU's lane during this load, from the first time on that its
        buffer was pressed hard.

        :return list: how far the load had fed each time, in mm
        """
        tried = self._bmcu_tried or []
        first = next((i for i, (_, pct) in enumerate(tried) if pct >= BMCU_SLIP_PCT), len(tried))
        return [mm for mm, _ in tried[first:]]

    def _bmcu_feed_left_s(self, expect_mm: Optional[float]) -> Optional[float]:
        """
        How long a BMCU's feed has left that was only stopped for the extruder to try, so it goes on
        when the extruder misses the filament. Missed BMCU_END_TRIES times where a known path ends,
        the lane is at the gears and would only be ground there.

        :param expect_mm: how far the whole load should feed, in mm
        :return float: the time, in seconds, or None when the feed does not go on
        """
        end_mm = (expect_mm or 0.0) - GRIP_BACK_MM
        if (self.afc_bowden_length != DEFAULT_BOWDEN_MM
            and sum(mm >= end_mm for mm in self._bmcu_missed()) >= BMCU_END_TRIES):
            return None
        return self._bmcu_left_s

    def _feed_until_sensor(self, cur_lane: Any, timeout: Optional[float] = None,
                           limit_mm: Optional[float] = None,
                           expect_mm: Optional[float] = None) -> bool:
        """
        Drive the AMS forward until the toolhead sensor triggers, then STOP it.

        :param cur_lane: The lane being loaded
        :param timeout: Seconds to keep trying (default ``load_retry_timeout``)
        :param limit_mm: Stop once the unit's odometer shows the load has fed this far (sets
        ``_load_overfed``); None for no limit but a boxed unit's (see `_fed_out_mm`)
        :param expect_mm: How far an AMS Lite or BMCU lane should feed before it arrives, when that
        is known; None for no jam call, and for no end on a BMCU's buffer before it is full
        :return bool: True once the sensor triggers (AMS stopped), else False
        """
        if timeout is None:
            timeout = self.load_retry_timeout
        self._arrival_driving = False
        self._arrival_short_said = False
        lite = self._is_lite()
        sensor = self._load_ends_at_sensor(cur_lane)
        self._bmcu_stop_mm = None
        self._bmcu_left_s = None
        self._bmcu_end_pct = BMCU_TRY_PCT
        self._lite_fault_err = None
        self._lite_stall_mm = None
        if (sensor
            and self._toolhead_sensor_triggered(cur_lane)):
            self.stop()
            return True
        attempt_t0 = self.afc.reactor.monotonic()
        deadline = attempt_t0 + timeout
        last_kick = -1.0
        kicks = 0
        latched_since = None  # when ustate first read STALLED
        # The odometer an AMS Lite or a load with no sensor goes by, how long the bridge had been
        # heard when it last moved, and whether this attempt saw an AMS Lite fault-free.
        odom_pos: Optional[float] = None
        odom_t = 0.0
        odom_moved = False
        lite_clear = False
        gate_peak: Optional[float] = None
        # A BMCU that tells its real buffer level, and when it was last asked.
        asks_buffer = (not sensor
                       and self._tells_lanes())
        asked_t = attempt_t0
        levels: List[str] = []
        # How far it had fed when its buffer was last not pressed, and when it got pressed hard.
        free_mm = 0.0
        hard_mm: Optional[float] = None
        pressed_pct = (BMCU_HARD_PCT if self.afc_bowden_length == DEFAULT_BOWDEN_MM
                       else BMCU_PRESSED_PCT)
        # After a try with its buffer pressed this hard it may have been at the gears already, with
        # its wheel counting on. Then this load does not tell the path.
        counts = not self._bmcu_missed()

        def _at_gears(pos: Optional[float], fed: Optional[float]) -> bool:
            """
            End a feed no sensor ends where its odometer stopped.

            :param pos: the odometer at the gears, kept for the path measurement
            :param fed: how far this load had fed
            :return bool: True
            """
            if lite:
                self.stop()
            elif asks_buffer:
                # Left in its feed it can go on pushing at the gears, which grinds the filament.
                # Following, it holds still until the extruder draws.
                self.stop()
                self.bridge_finish(cur_lane)
            # Another BMCU goes on holding the filament at the gears. The bridge reads its odometer
            # only during a feed, and the grip check needs it, so the feed stays on until then.
            self._load_odom_at_sensor = pos if counts else None
            self._lite_stall_mm = fed
            self.logger.debug(f"{self.name}: {cur_lane.name} stopped "
                              f"{fed or 0.0:.0f}mm in by the {self._odom_unit_word()}'s odometer; "
                              f"taking it as at the extruder gears"
                              + (f"; mm:percent {' '.join(levels[-40:])}" if levels else ""))
            return True
        self._fault_said_this_load = False  # once per load, not per kick
        while self.afc.reactor.monotonic() < deadline:
            now = self.afc.reactor.monotonic()
            if self._feed_must_end(cur_lane):
                break
            # A kick would clear its fault and feed again, a retry its user never asked for.
            lf = self._lite_fault() if lite else None
            gate = self._buffer_gate_reading(cur_lane) if sensor else None
            if gate is not None:
                gate_peak = max(gate_peak or 0.0, gate["smoothed"])
            if (now - last_kick >= self.load_retry_interval
                and lf is None):
                kicks += 1
                last_kick = now
                gate_s = (f"; {self._describe_gate(gate, gate_peak)}"
                          if gate is not None else "")
                self.logger.debug(f"{self.name}: feeding {cur_lane.name} to sensor "
                                  f"(kick {kicks}); letting the AMS run its own retry{gate_s}")
                self.feed(cur_lane, self.load_retry_pulse)
            # The AMS recovers under a continued request, except "state_switch finish, fail,
            # retry:5" (AMS 2 and HT).
            # Per attempt: the re-home between attempts can unlatch a stuck unit.
            if self._bridge.gave_up_since(attempt_t0, addr=self.dry_dev_addr):
                self.logger.warning(f"{self.name}: {cur_lane.name} -- the AMS says "
                                    f"it has STOPPED retrying, so this load stops asking. "
                                    f"Clear the path at the unit. {_RETRY_HINT}.")
                break
            # The AMS 1's give-up: ustate latched at 7 past STALL_LATCH_S (a retrying unit reads 2).
            _ustate = self._unit_state(self._bridge.latest_status())
            _hold = afcBambuAMS.STALL_LATCH_S
            if lite:
                pass
            elif _ustate == afcBambuAMS.AMS_STATE_STALLED:
                if latched_since is None:
                    latched_since = now
                elif now - latched_since >= _hold:
                    self.logger.warning(f"{self.name}: {cur_lane.name} -- the unit "
                                        f"has reported STALLED for {_hold:.0f}s without "
                                        f"clearing, so this attempt stops feeding and hands "
                                        f"over to the recovery re-home.")
                    break
            else:
                latched_since = None  # working again
            if (self._ams_declared_fault()
                and not self._fault_said_this_load):
                self._fault_said_this_load = True
                # The unit recovers itself and the load carries on.
                self.logger.debug(f"{self.name}: {cur_lane.name} -- the AMS "
                                  f"reported a fault during the load; still feeding, the "
                                  f"unit runs its own recovery while the request continues")
            self._take_odom_start(cur_lane)
            if (not lite
                and self._printer_arrival(cur_lane, gate)):
                return True
            if (sensor
                and self._toolhead_sensor_triggered(cur_lane)):
                if self._is_bmcu():
                    # It keeps climbing once the extruder takes over.
                    self._load_odom_at_sensor = self._feed_odom_mm(cur_lane)
                    self._press_to_gears(cur_lane)
                    self.stop()
                else:
                    self.stop()  # so the AMS can't retract it
                    self._load_odom_at_sensor = self._feed_odom_mm(cur_lane)
                gate_s = (f" ({self._describe_gate(gate)})"
                          if gate is not None else "")
                # AFC's load path narrates a clean load.
                if kicks:
                    self.logger.debug(f"{self.name}: {cur_lane.name} reached the "
                                      f"toolhead sensor after {kicks} feed kick(s){gate_s}")
                else:
                    self.logger.debug(f"{self.name}: sensor triggered for "
                                      f"{cur_lane.name}, AMS stopped{gate_s}")
                return True
            if (asks_buffer
                and now - asked_t >= BMCU_STATUS_S):
                asked_t = now
                level = self._bmcu_buffer(cur_lane)
                if level is not None:
                    self._bmcu_end_pct = level
                    pos = self._feed_odom_mm(cur_lane)
                    fed = self._load_fed_mm(cur_lane)
                    levels.append(f"{fed or 0.0:.0f}:{level}")
                    if level < pressed_pct:
                        free_mm = fed or free_mm
                    if level < BMCU_SLIP_PCT:
                        hard_mm = None
                    elif hard_mm is None:
                        hard_mm = fed
                    if (level >= BMCU_FULL_PCT
                        and (fed or 0.0) >= LITE_JAM_SHARE * (expect_mm or 0.0)):
                        self.logger.debug(f"{self.name}: {cur_lane.name} pressed its buffer to "
                                          f"{level}%")
                        return _at_gears(pos, fed)
                    past = self._past_gears(level, fed, free_mm, hard_mm, expect_mm)
                    if past is not None:
                        self.logger.debug(f"{self.name}: {cur_lane.name} may be at the extruder "
                                          f"with its buffer at {level}%; seeing if it takes it")
                        self._bmcu_left_s = deadline - now
                        return _at_gears(None if pos is None else pos - past, fed)
            fed_out = self._fed_out_mm()
            if fed_out is not None:
                self._load_overfed = fed_out
                break
            if limit_mm is not None:
                fed = self._load_fed_mm(cur_lane)
                if (fed is not None
                    and fed > limit_mm):
                    self._load_overfed = fed
                    break
            if (lite
                or not sensor):
                pos = self._feed_odom_mm(cur_lane)
                fed = self._load_fed_mm(cur_lane)
                heard = self._heard_s()
                if pos is not None:
                    if odom_pos is None:
                        odom_pos, odom_t = pos, heard
                    elif abs(pos - odom_pos) >= LITE_ODOM_STEP_MM / 2:
                        odom_pos, odom_t, odom_moved = pos, heard, True
                wait = LITE_STALL_S if odom_moved else LITE_START_S
                stalled = (odom_pos is not None
                           and heard - odom_t >= wait)
                short = (expect_mm is not None
                         and fed is not None
                         and fed < LITE_JAM_SHARE * expect_mm)
                if not lite:
                    if (stalled
                        and odom_moved):
                        # Short of the path, the tip can still be at the extruder: an unload that
                        # slipped left it further out. The grip check tells.
                        if short:
                            self._bmcu_stop_mm = fed
                        return _at_gears(pos, fed)
                    if stalled:
                        self._bmcu_stop_mm = 0.0
                        break
                elif lf is None:
                    lite_clear = True
                elif (lite_clear
                      or now - attempt_t0 >= LITE_FAULT_GRACE_S):
                    # An earlier fault can show until the bridge's clear takes.
                    self._lite_fault_err = lf
                    if (sensor
                        or short):
                        self._lite_stall_mm = fed
                        break
                    return _at_gears(pos, fed)
                if (lite
                    and stalled
                    and not sensor
                    and not short):
                    return _at_gears(pos, fed)
            # With a sensor, the end of the tube is not the toolhead when the path binds.
            self.afc.reactor.pause(now + 0.05)
        self._stop_feed(cur_lane)
        if levels:
            self.logger.debug(f"{self.name}: {cur_lane.name} never filled its buffer; "
                              f"mm:percent {' '.join(levels[-40:])}")
        gate = self._buffer_gate_reading(cur_lane) if sensor else None
        if gate is not None:
            self.logger.debug(f"{self.name}: {cur_lane.name} feed ended without "
                              f"the buffer calling the load; "
                              f"{self._describe_gate(gate, gate_peak)}")
        return False

    def _log_delta(self, msg: str, debug: bool = True) -> None:
        """
        Log a stage with AFC's delta-time logger, starting its clock when nothing has.

        :param msg: the stage name to record
        :param debug: log at debug level
        """
        dt = self.afc.afcDeltaTime
        if dt.start_time is None:
            dt.set_start_time()
        dt.log_with_time(msg, debug=debug)

    def _settle_seqs(self) -> Optional[tuple]:
        """
        The three completion counters that mean "the unit has stopped moving".

        :return tuple: (finish, switch, assist) sequences, or None with no bridge
        """
        b = self._bridge
        if b is None:
            return None
        return (b.last_finish(self.ams_index)[0], b.last_switch_finish(self.ams_index)[0],
                b.last_assist_done(self.ams_index))

    def _wait_arrival_settle(self) -> float:
        """
        Wait for the unit to report it has stopped, capped at the configured gap.

        :return float: seconds actually waited
        """
        cap = self.arrival_assist_delay_s
        if cap <= 0:
            return 0.0
        reactor = self.afc.reactor
        t0 = reactor.monotonic()
        base = self._settle_seqs()
        deadline = t0 + cap
        while True:
            now = reactor.monotonic()
            if now >= deadline:
                return now - t0
            if base is not None:
                cur = self._settle_seqs()
                if (cur is not None
                    and cur != base):
                    return now - t0
            reactor.pause(min(now + 0.05, deadline))

    def _printer_arrival(self, cur_lane: Any, gate: Optional[dict]) -> bool:
        """
        Hand a buffer-sensed load over the way a Bambu printer does.

        :param cur_lane: the lane being loaded
        :param gate: this poll's _buffer_gate_reading, or None
        :return bool: True once the arrival was handed over
        """
        if (self.arrival_handoff != "printer"
            or gate is None
            or self._bridge is None):
            return False
        if gate["fps"] < self.arrival_buffer:
            return False
        path = self.afc_bowden_length
        if path >= DEFAULT_BOWDEN_MM:
            return False
        pos = self._feed_odom_mm(cur_lane)
        if (pos is None
            or pos < path - ARRIVAL_PATH_MARGIN_MM):
            if not self._arrival_short_said:
                self._arrival_short_said = True
                where = "unknown" if pos is None else f"{pos:.0f}mm"
                self.logger.debug(f"{self.name}: {cur_lane.name} buffer at "
                                  f"{gate['fps']:.2f} with the odometer at {where} of a "
                                  f"{path:.0f}mm path; not the arrival yet")
            return False
        slot = self._slot_of(cur_lane)
        if slot is None:
            return False
        self._arrival_mark = self._bridge.last_finish(self.ams_index)[0]
        self._arrival_t = self.afc.reactor.monotonic()
        self._bridge.send({"cmd": "arrived", "unit": self.ams_index, "slot": slot})
        self.feed(cur_lane, ARRIVAL_DRIVE_MM)
        self._arrival_driving = True
        self._load_odom_at_sensor = self._feed_odom_mm(cur_lane)
        self.logger.debug(f"{self.name}: {cur_lane.name} arrived, buffer at "
                          f"{gate['fps']:.2f} (handoff at {self.arrival_buffer:.2f}); "
                          f"still driving with the arrived flag so the AMS ends its own feed")
        return True

    def _wait_printer_arrival(self) -> float:
        """
        Wait out the arrival window after _printer_arrival.

        :return float: seconds since the arrival
        """
        reactor = self.afc.reactor
        t0 = self._arrival_t or reactor.monotonic()
        mark = self._arrival_mark
        cap = max(self.arrival_assist_delay_s, ARRIVAL_MIN_S)
        said = ""
        while True:
            now = reactor.monotonic()
            if now - t0 >= cap:
                break
            seq, _ok, text = self._bridge.last_finish(self.ams_index)
            if (mark is not None
                and seq != mark):
                said = text
                if now - t0 >= ARRIVAL_MIN_S:
                    break
            reactor.pause(now + 0.05)
        waited = reactor.monotonic() - t0
        self.logger.debug(f"{self.name}: arrival handoff took {waited:.2f}s; "
                          f"AMS said: {said.strip() or 'nothing'}")
        return waited

    def _advance_into_extruder(self, cur_lane: Any, cur_extruder: Any,
                               load_to_gears: bool = False) -> None:
        """
        Hand the filament to the extruder without fighting the AMS for it.

        :param cur_lane: the lane whose filament just reached the sensor
        :param cur_extruder: the extruder that will pull it in
        :param load_to_gears: leave the filament where it arrived, with no extruder move
        """
        afc = self.afc
        tool_stn = 0 if load_to_gears else cur_extruder.tool_stn
        speed = cur_extruder.tool_load_speed
        cur_lane.activate_toolhead_extruder()
        bite = min(self.tool_bite_mm, tool_stn) if tool_stn > 0 else 0.0
        if bite > 0:
            afc.move_e_pos(bite, speed, "tool bite")
            self._log_delta("Bambu: tool bite")
        if self._arrival_driving:
            waited = self._wait_printer_arrival()
            self._arrival_driving = False
            # The handoff fires short of the gears.
            pos = self._feed_odom_mm(cur_lane)
            if pos is not None:
                self._load_odom_at_sensor = pos
        elif self._load_ends_at_sensor(cur_lane):
            waited = self._wait_arrival_settle()
        else:
            # Its odometer standing still is what called the arrival.
            waited = 0.0
        self._log_delta(f"Bambu: unit settled ({waited:.2f}s of "
                        f"{self.arrival_assist_delay_s:.2f}s)")
        if not self._is_bmcu():
            # A BMCU still holds its feed against the gears, which pushes as the extruder pulls.
            self.set_feed_assist(cur_lane, True)  # hold mode:4 via AP2 sync
        if tool_stn > bite:
            afc.move_e_pos(tool_stn - bite, speed, "tool stn")
            self._log_delta(f"Bambu: tool_stn queued ({tool_stn - bite:.0f}mm @ {speed:.0f}mm/s)")

    def unit_load_lane(self, cur_lane: Any, cur_extruder: Any = None,
                       load_to_gears: bool = False, *, gcmd: AFCGcmd) -> bool:
        """
        Load a lane to the toolhead, with the follower tick held off throughout.

        :param cur_lane: Lane to load
        :param cur_extruder: Extruder the lane loads into (defaults to the lane's)
        :param load_to_gears: Stop after loading filament to the extruder gears or sensor.
        :param gcmd: command context the load runs within
        :return bool: True on a verified load, False on failure
        """
        self._load_in_progress = True
        self._bmcu_reeled = False
        if self._runout_empty:
            # A unit stalls once a run-out tail leaves its feeder.
            self._clear_latched_error(cur_lane, "the load")
        self._runout_empty.discard(cur_lane.name)
        self._tails.pop(cur_lane.name, None)
        before = self._following_lane
        if (before is not None
            and before is not cur_lane
            and not before.tool_loaded):
            # A printed tail ends without an unload, so its lane's assist can still be on.
            self.set_feed_assist(before, False)
        # A fresh load puts filament back on the AMS side.
        if self._reeled_home_lane == cur_lane.name:
            self._reeled_home_lane = None
        if self._runout_drain is not None:
            self._end_runout_drain(f"{cur_lane.name} is loading")
        try:
            loaded = self._unit_load_lane(cur_lane, cur_extruder, load_to_gears, gcmd=gcmd)
            if (not loaded
                and self._is_bmcu()
                and not self._bmcu_reeled):
                self._reel_back_bmcu(cur_lane, gcmd)
            return loaded
        except Exception:
            if (self._is_bmcu()
                and not self._bmcu_reeled):
                # Or it goes on pushing.
                self._reel_back_bmcu(cur_lane, gcmd)
            raise
        finally:
            self._load_in_progress = False

    def _unit_load_lane(self, cur_lane: Any, cur_extruder: Any = None,
                        load_to_gears: bool = False, *, gcmd: AFCGcmd) -> bool:
        """
        Full toolhead load for a stepperless Bambu AMS lane.

        :param cur_lane: Lane to load
        :param cur_extruder: Extruder the lane loads into (defaults to the lane's)
        :param load_to_gears: Stop after loading filament to the extruder gears or sensor.
        :param gcmd: command context the load runs within
        :return bool: True on a verified load, False on failure
        """
        afc = self.afc
        # So a forgotten ENABLE=0 cannot leave the next print without assist.
        self._follow_manual_off = False
        self._follow_fault_hold = False
        # A fault from before the load is not its own.
        self._ack_faults()
        self._declared_fault_text = None
        self._lite_fault_err = None
        self._lite_stall_mm = None
        # The odometer range places a failure upstream or downstream of the AMS. An AMS Lite's and a
        # BMCU's odometer is the one of the lane they have selected.
        self._load_odom_lo = None
        self._load_odom_hi = None
        self._load_odom_slot = (self._slot_of(cur_lane)
                                if (self._is_lite()
                                    or self._is_bmcu()) else None)
        # Not from inside the recovery: its CHANGE_TOOL lands here and would retrigger itself.
        if not self._in_auto_recover:
            self._auto_recover_armed = False
        self._follow_fault_saw_pause = False
        if cur_extruder is None:
            cur_extruder = cur_lane.extruder_obj
        if self._bridge is None:
            return self._load_failed(cur_lane, f"Load failed: {self.name} is not connected to a "
                                     f"BridgeBox. Check serial_port in its section, then restart "
                                     f"Klipper.", gcmd)
        # Never push into an occupied toolhead.
        sensor = self._load_ends_at_sensor(cur_lane)
        if (sensor
            and self._toolhead_sensor_triggered(cur_lane)):
            return self._load_failed(cur_lane, f"Toolhead sensor already detects filament before "
                                     f"loading {cur_lane.name}.\nClear the toolhead before "
                                     f"loading (manually retract or run AFC_RESET for "
                                     f"{cur_lane.name}).", gcmd)

        self._stage_again(cur_lane, gcmd)
        self._wait_staged(cur_lane)
        # tube_len is narrated by the feeding unit.
        self._bridge.set_active_unit(self.ams_index)
        ok, _slot = self.select_lane(cur_lane, gcmd=gcmd)
        if not ok:
            return self._load_failed(cur_lane, f"Load failed: it is not mapped to a slot of "
                                     f"{self.name}. Check its unit setting, then restart Klipper.",
                                     gcmd)

        # DEFAULT_BOWDEN_MM is long enough for the first load to finish so the AMS can measure.
        self._adopt_measured_path()
        if cur_lane.loaded_to_hub:
            feed_dist = self.afc_bowden_length
        else:
            feed_dist = self.afc_bowden_length + DIST_HUB_MM
        # Only a full-path load with no re-home may change an adopted path length.
        self._load_full_path = not cur_lane.loaded_to_hub
        self._load_retried = False

        lite = self._is_lite()
        by_odom = (self._is_bmcu()
                   and not sensor)
        # The deadline covers the whole retry cycle.
        speed = LITE_MMPS if self._is_lite() else DEADLINE_MMPS
        bulk_time = (feed_dist / speed) if speed > 0 else 0.0
        timeout = min(bulk_time + self.load_retry_timeout, LOAD_SENSOR_MAX_S)
        # An AMS Lite reports how far it fed, so its load also stops at the path plus
        # LITE_OVERFEED_MM. A BMCU's with no sensor stops BMCU_OVERFEED_SHARE past it, once its path
        # is known.
        path_known = self.afc_bowden_length != DEFAULT_BOWDEN_MM
        over_mm = LITE_OVERFEED_MM
        if by_odom:
            over_mm = max(over_mm, BMCU_OVERFEED_SHARE * self.afc_bowden_length)
        limit_mm = (self.afc_bowden_length + over_mm
                    if (lite
                        or (by_odom
                            and path_known)) else None)
        if (by_odom
            and limit_mm is not None):
            # The length ends the feed, not the clock.
            timeout = min(limit_mm / PULL_BACK_MMPS + self.load_retry_timeout, LOAD_SENSOR_MAX_S)
        # Only a spool inserted this session has a known travel.
        slot = self._slot_of(cur_lane)
        fresh = self._lite_fresh
        expect_mm = (self.afc_bowden_length
                     if (lite
                         and slot in fresh
                         and path_known)
                     else None)
        self._bmcu_from_home = (slot not in self._bmcu_parked
                                and slot not in self._bmcu_unsure)
        out = self._staged_out(slot)
        self._bmcu_out.pop(slot, None)
        # One staged before this start is likely as far out as `dist_hub` says now. That does for a
        # first path, measured from its home, not to replace one.
        self._bmcu_load_out = out
        if slot in self._bmcu_parked:
            self._bmcu_load_out = 0.0
        elif (pulls_home(self.fw_version, self.fw_model)
              and (slot not in self._bmcu_stage
                   or ((out
                        or path_known)
                       and slot in self._bmcu_unsure))):
            self._bmcu_load_out = None
        if by_odom:
            expect_mm = self.afc_bowden_length if path_known else self.ODOM_PATH_MIN_MM
            if slot in self._bmcu_parked:
                expect_mm = min(expect_mm, self._bmcu_parked.pop(slot))
            elif path_known:
                expect_mm = max(expect_mm - out, self.ODOM_PATH_MIN_MM)
        if (slot is not None
            and self._is_bmcu()
            and not takes_pull_back(self.fw_version, self.fw_model)):
            # Until its unload says where the tip is again.
            self._bmcu_unsure.add(slot)
        self._load_overfed = None
        self._bmcu_tried = (None if (load_to_gears
                                     or cur_extruder.tool_stn < LITE_GRIP_MIN_STN_MM) else [])
        self._hold_odom_start(cur_lane)
        self._load_odom_at_sensor = None
        # So a reading left from an earlier load is not adopted as this one's.
        self._load_t0 = afc.reactor.monotonic()
        # A busy unit skips its preload, and mode 03 cannot move filament the feeder has not brought
        # up.
        _dry_now = self._heating_now()
        if _dry_now:
            self.logger.debug(f"{self.name}: skipping the pre-load prime -- the "
                              f"chamber is drying and mode 09/7F arms the follower before "
                              f"the select, which the printer never does")
        # A BMCU has no preload: it would feed at once, before its odometer is read for this load.
        if (not self._is_ht()
            and not self._is_lite()
            and not self._is_bmcu()
            and not _dry_now):
            self._bridge.send({"cmd": "prime", "unit": self.ams_index, "slot": slot})
        self.feed(cur_lane, feed_dist)
        loaded = self._feed_until_sensor(cur_lane, timeout, limit_mm, expect_mm)
        # Printer "Retry": re-home (0F/0E) and feed again.
        attempts = self.load_recover_attempts
        if (self._declared_fault_text
            and attempts > 0
            and not loaded):
            attempts = 0
            routine_info(self.logger, f"{self.name}: {cur_lane.name} -- the AMS declared a "
                                      f"fault after its own retries, so there is no re-home retry; "
                                      f"reporting the failure now.")
        # The A1 leaves its own stall to its user, and a retry with no sensor on a BMCU would push
        # blind at whatever stopped it.
        if (by_odom
            or self._lite_fault_err is not None):
            attempts = 0

        # A unit that dropped its tray selection is not listening.
        def _not_listening() -> str:
            """
            Describe why the unit is not answering, for the error text.

            :return str: the description
            """
            _addr = self.dry_dev_addr
            _br = self._bridge
            # The give-up test relies on what the unit said, so rounds would run in full.
            if not _br.is_connected():
                return "the link to it is down"
            if not _br.gave_up_since(self._load_t0, addr=_addr):
                return ""
            _no_tray = _br.no_tray_since(self._load_t0, addr=_addr)
            _dropped = _br.writes_dropped_since(self._load_t0)
            return " and ".join(
                w for w, on in (
                    ("it is rejecting moves with no tray selected", _no_tray),
                    ("the BridgeBox is dropping commands to it", _dropped))
                if on)
        recover = 0
        # A load that fed past its path would only do so again.
        while (not loaded
               and recover < attempts
               and self._load_overfed is None
               and not self.printer.is_shutdown()):
            why = _not_listening()
            if why:
                routine_info(self.logger, f"{self.name}: {cur_lane.name} -- the AMS gave "
                                          f"up AND {why}, so it is not listening; failing now "
                                          f"instead of re-homing into a unit that cannot answer. "
                                          f"{_RETRY_HINT}.")
                break
            recover += 1
            # A re-home unstages the bay and a drying unit holds its preload, so every retry would
            # feed an "empty" bay.
            _hot = self._heating_now()
            _how = ("retrying without the re-home -- the chamber is drying "
                    "and a park would unstage the bay" if _hot
                    else "re-homing AMS and retrying")
            routine_info(self.logger, f"{self.name}: load of {cur_lane.name} stalled; "
                                      f"{_how} (recover {recover}/{attempts})")
            self.stop()
            if not _hot:
                self.rehome()  # ~3 s mode-0F/0E reset
            # The odometer moves with the re-home.
            self._hold_odom_start(cur_lane)
            self._load_full_path = False
            self._load_retried = True
            self.feed(cur_lane, feed_dist)
            loaded = self._feed_until_sensor(cur_lane, timeout, limit_mm, expect_mm)
        fresh.discard(slot)
        if not loaded:
            # Before any reel back, which moves the odometer too.
            span = self._load_odom_span_mm()
            # Only a boxed unit has no limit_mm and can still feed too far.
            fed_out = (self._load_overfed is not None
                       and limit_mm is None)
            # The AMS retries loads itself, so a miss stays staged unless reel_back_on_load_fail is
            # set.
            reeled = False
            if self._is_bmcu():
                reeled = self._reel_back_bmcu(cur_lane, gcmd)
                tail = ("pulled it back to the BMCU" if reeled
                        else "could not pull it all the way back -- check it at the BMCU")
            elif (self._declared_fault_text
                  or fed_out
                  or self.reel_back_on_load_fail):
                try:
                    reeled = self._reel_back_fed(cur_lane, gcmd)
                except Exception as e:
                    self.logger.warning(f"{self.name}: reel-back after failed load "
                                        f"of {cur_lane.name} did not complete: {e}")
                    self.logger.debug(f"{self.name}: the reel-back of {cur_lane.name}",
                                      traceback=traceback.format_exc())
                tail = ("reeled it back to the bay" if reeled
                        else "could not reel it back -- clear the path manually")
                if (reeled
                    and lite):
                    # It only lets the tray go.
                    tail = "released it -- pull the filament out at the AMS Lite"
            else:
                tail = ("left it staged -- the AMS keeps retrying; clear "
                        "the path manually if it can't finish")
            # Quote the unit when it gave up, since that differs from running out of time.
            lite_err = self._lite_fault_err
            if lite_err is not None:
                cause = self._lite_stall_cause(cur_lane, lite_err,
                                               self._lite_stall_mm,
                                               expect_mm, sensor)
            elif self._bmcu_stop_mm is not None:
                cause = self._bmcu_stop_cause(cur_lane)
            elif fed_out:
                cause = (f"The AMS fed {cur_lane.name} {self._load_overfed:.0f}mm and it never "
                         f"reached the toolhead sensor, so the feed was stopped; {tail}.\n"
                         f"Check that the tube from the AMS to the toolhead is connected and "
                         f"clear, and that the toolhead sensor is reading. {_RETRY_HINT}.")
            elif self._declared_fault_text:
                cause = (f"The AMS declared a fault during the load and stopped "
                         f"trying; {tail}.\nAMS said: {_fault_reason(self._declared_fault_text)}\n"
                         f"Clear the path at the unit. {_RETRY_HINT}.")
            elif self._load_overfed is not None:
                end = ("reached the toolhead sensor" if sensor
                       else "stopped at the extruder gears")
                check = (" and that the toolhead sensor is reading" if sensor
                         else "")
                cause = (f"The {self._odom_unit_word()} fed {cur_lane.name} "
                         f"{self._load_overfed:.0f}mm, past its {limit_mm:.0f}mm "
                         f"limit (the {self.afc_bowden_length:.0f}mm path plus "
                         f"{over_mm:.0f}mm), and it never {end}, so "
                         f"the feed was stopped.\nCheck that the tube from the "
                         f"{self._odom_unit_word()} to the toolhead is connected{check}. "
                         f"{_RETRY_HINT}.")
            elif not sensor:
                cause = (f"The {self._odom_unit_word()} never showed where {cur_lane.name} "
                         f"stopped within {timeout:.0f}s; {tail}.\n"
                         f"With no toolhead sensor its odometer ends the "
                         f"load, so check that the BridgeBox is reporting it. {_RETRY_HINT}.")
            else:
                cause = (f"Filament did not reach the toolhead sensor for "
                         f"{cur_lane.name} within {timeout:.0f}s; {tail}.\n"
                         f"Check the path from the bay to the toolhead, and "
                         f"that the toolhead sensor is reading. The AMS meters "
                         f"this feed itself, so the distance is not a setting "
                         f"to tune.\n{_RETRY_HINT}.")
            # The odometer span places a blockage upstream or downstream of the AMS, where the unit
            # did not end the load itself.
            if (span is not None
                and lite_err is None
                and self._bmcu_stop_mm is None
                and self._load_overfed is None):
                cause = f"{cause}\n{self._jam_location(span)}"
            return self._load_failed(cur_lane, cause, gcmd)

        # The bowden feed is the biggest and most variable part (it includes AMS retries).
        self._log_delta("Bambu: fed to toolhead sensor")

        # mode-07 "STEP7:finish" so the load commits. A BMCU's waits until the extruder has it.
        if not self._is_bmcu():
            self.bridge_finish(cur_lane)
        if (lite
            and self._lite_fault_err is not None):
            # A sensorless AMS Lite flagged a stall at the gears: clear it, hold the tray.
            routine_info(self.logger, f"{self.name}: the AMS Lite stopped {cur_lane.name} "
                                      f"itself ({self._lite_fault_words(self._lite_fault_err)}); "
                                      f"clearing it and checking that the extruder takes it")
            self.rehome()
            afc.reactor.pause(afc.reactor.monotonic() + LITE_CLEAR_S)
            self.select_lane(cur_lane, gcmd=gcmd)
        grip0 = self._feed_odom_mm(cur_lane) if lite else None
        mark: Any = None
        if by_odom:
            mark = self._grip_odom_mm(cur_lane)
        elif not lite:
            mark = self._grip_mark()

        self._behind_tail = self._stopped_behind_tail(cur_lane, cur_extruder)

        # No re-select at arrival: a mode-09 select pulls the tray back and jams.
        try:
            self._advance_into_extruder(cur_lane, cur_extruder, load_to_gears)
        except Exception as e:
            self.logger.warning(f"{self.name}: tool_stn advance failed for "
                                f"{cur_lane.name}: {e}")
            self.logger.debug(f"{self.name}: the tool_stn advance of {cur_lane.name}",
                              traceback=traceback.format_exc())
            self._stop_feed(cur_lane)

        # The filament can fall back after the trigger, such as a dead link dropping the assist.
        if (sensor
            and not self._toolhead_sensor_triggered(cur_lane)):
            dropped = ""
            if not self._bridge.is_connected():
                dropped = (" The link to the BridgeBox is down, so the assist "
                           "that holds the filament through the advance was "
                           "dropped -- restore it before retrying.")
            cause = (f"reached the toolhead sensor and then "
                     f"LOST it during the {cur_extruder.tool_stn}"
                     f"mm advance, so the filament is not at the toolhead. It "
                     f"was not loaded, whatever the feed reported.{dropped}\n"
                     f"Check the path at the extruder and that the AMS still "
                     f"has the filament. {_RETRY_HINT}.")
            self._stop_feed(cur_lane)
            return self._load_failed(cur_lane, cause, gcmd)
        if load_to_gears:
            # The extruder pulled nothing, so there is no grip to check.
            cause = None
        elif lite:
            cause = self._odom_grip_check(cur_lane, cur_extruder, grip0)
        else:
            grip_check: Any = self._odom_grip_check if by_odom else self._boxed_grip_check
            cause = grip_check(cur_lane, cur_extruder, mark)
            retries = GRIP_RETRIES
            stop_mm = self._bmcu_stop_mm
            tries = 0
            fed_to = self._lite_stall_mm or 0.0
            gained = 0.0
            arrived = True
            while (cause is not None
                   and (tries < retries
                        or self._bmcu_feed_left_s(expect_mm) is not None
                        or (retries
                            and by_odom
                            and gained >= GRIP_BACK_MM
                            and tries < BMCU_REFEEDS_MAX))):
                again_s = timeout
                left_s = self._bmcu_feed_left_s(expect_mm)
                if left_s is None:
                    tries += 1
                    routine_info(self.logger, f"{self.name}: {cause} Backing it off "
                                              f"{GRIP_BACK_MM:.0f}mm and feeding it again "
                                              f"(try {tries}).")
                else:
                    # It was only stopped to see if the extruder takes it, so its feed goes on.
                    again_s = min(timeout, left_s + GRIP_BACK_MM / BMCU_SLOW_MMPS)
                    routine_info(self.logger, f"{self.name}: the extruder does not have "
                                              f"{cur_lane.name} yet. Backing it off "
                                              f"{GRIP_BACK_MM:.0f}mm and feeding on.")
                arrived, mark = self._grip_refeed(cur_lane, cur_extruder, feed_dist, again_s, gcmd,
                                                  limit_mm, expect_mm)
                if not arrived:
                    end = (f"within {again_s:.0f}s" if self._load_overfed is None
                           else f"before the load had fed {self._load_overfed:.0f}mm")
                    cause = (f"was backed off "
                             f"{GRIP_BACK_MM:.0f}mm because the extruder did "
                             f"not take it, and the feed did not bring it "
                             f"back to the {'extruder' if by_odom else 'toolhead sensor'} "
                             f"{end}.")
                    break
                if self._bmcu_left_s is None:
                    gained = (self._lite_stall_mm or 0.0) - fed_to
                    fed_to += gained
                cause = grip_check(cur_lane, cur_extruder, mark)
            if cause is not None:
                # Reeled into the bay, as after a declared fault.
                if not self._grip_reel_back(cur_lane, cur_extruder, gcmd):
                    where = (" It could not be reeled back into the bay, so "
                             "clear the path by hand.")
                elif (tries
                      and arrived):
                    where = (" Feeding it again did not help, so it was "
                             "reeled back into the bay.")
                else:
                    where = " It was reeled back into the bay."
                if stop_mm:
                    where += (f" The BMCU first stopped {stop_mm:.0f}mm into the "
                              f"{self.afc_bowden_length:.0f}mm path, so also check the tube for a "
                              f"blockage.")
                cause = (f"{cause}{where}\nCheck that the filament reaches "
                         f"the extruder gears and that they turn. {_RETRY_HINT}.")
        if cause is not None:
            # A BMCU has its lane home by now. What ends its feed would have it hold the lane in
            # use again, and then it pulls no new spool in.
            self.stop()
            return self._load_failed(cur_lane, cause, gcmd)
        if self._is_bmcu():
            # The extruder has it now, so the BMCU leaves its feed for the follow.
            afc.toolhead.wait_moves()
            if by_odom:
                # A feed that ran on for the grip check would undo the finish.
                self.stop()
            self.bridge_finish(cur_lane)
            self.set_feed_assist(cur_lane, True)
        cur_lane.loaded_to_hub = True
        cur_lane.status = AFCLaneState.TOOL_LOADED
        self._failed_load_lane = None
        # So the follower's first tick does not report the load's retries as a fault.
        self._ack_faults()
        # The unit reports it at the end of a load.
        _mm, _src = self._path_measurement()
        self._path_wait_load = False
        if cur_extruder.name in self._tail_ends:
            # It stopped at the end of a tail, so it is not the whole path.
            self._tail_ends.discard(cur_extruder.name)
            self._path_wait_load = True
        else:
            self._adopt_measured_path(_mm, _src, update=True)
            self._note_tail_path(cur_lane, _mm, _src)
        afc.save_vars()
        return True

    def _load_failed(self, lane: Any, cause: str, gcmd: AFCGcmd) -> bool:
        """
        Report a failed load, and pause a print for it.

        :param lane: the lane that did not load
        :param cause: what went wrong and what to do about it
        :param gcmd: command context the pause runs through
        :return bool: False, for the load to return
        """
        printing = self.afc.function.in_print()
        if printing:
            # The mid-print stall detector never runs for it.
            self._fault_lane = lane
            self._resume_needs_reload = True
        else:
            self._failed_load_lane = lane
        self.afc.error.handle_lane_failure(lane, cause, pause=printing, gcmd=gcmd)
        return False

    def _published_slots(self) -> List[Dict[str, Any]]:
        """
        The slots this unit reports, trimmed to the bays it actually has.

        :return list: a copy of the record of each bay, with ``scanning`` in it, so a consumer can
        tell "not yet" from "no tag"
        """
        return [{**info, "scanning": self._scan_in_flight(slot)}
                for slot, info in enumerate(self._slots[:self.unit_slots])]

    def _uid_claimed_elsewhere(self, uid: Optional[str]) -> bool:
        """
        Whether another Bambu unit reports a present bay with this same UID.

        :param uid: The bay record's tag UID (may be None/"")
        :return bool: True when some other unit claims the same UID
        """
        uid = (uid or "").strip().lower()
        if not uid:
            return False
        for unit in self.afc.units.values():
            if (unit is self
                or not isinstance(unit, afcBambuAMS)):
                continue
            for other in unit._slots:
                if not other.get("present"):
                    continue
                if (other.get("rfid_uid") or "").strip().lower() == uid:
                    return True
        return False

    def _unbind_spool(self, lane: Any, reason: str = "the bay is empty") -> None:
        """
        Drop a lane's Spoolman link.

        :param lane: The lane to unbind
        :param reason: why the link is being dropped, for the log
        """
        if lane.spool_id in (None, "", 0):
            return
        self.logger.debug(f"{self.name}: unbinding {lane.name} from spool "
                          f"{lane.spool_id} -- {reason}")
        lane.spool_id = ''
        self._restore_config_tare(lane)

    @staticmethod
    def _restore_config_tare(lane: Any) -> None:
        """
        Give an unbound lane its configured empty-spool weight back.

        :param lane: the lane whose Spoolman link has just been dropped
        """
        lane.empty_spool_weight = lane._config.getfloat("empty_spool_weight", 190, minval=1)

    @property
    def _spool(self) -> Optional["BambuSpoolman"]:
        """
        The Spoolman delegate for this unit, or None without rfid: True.

        :return Optional[BambuSpoolman]: the delegate
        """
        if (self._spool_obj is None
            and self.rfid is not None):
            self._spool_obj = self.rfid.for_unit(self)
        return self._spool_obj

    @property
    def _measure(self) -> "BambuSpoolman":
        """
        What keeps this unit's measurements, with or without Spoolman.

        :return BambuSpoolman: the Spoolman delegate, or one that never talks to Spoolman
        """
        if self._spool is not None:
            return self._spool
        if self._meas_obj is None:
            from afc_lib.bambu.spoolman import measurement_only
            self._meas_obj = measurement_only(self)
        return self._meas_obj

    def _held_measurements(self) -> Dict[int, int]:
        """
        The percent each bay measured, as the AMS read it.

        :return Dict[int, int]: slot to percent, a new dict
        """
        return {} if self.pool else dict(self._measure._measured_remain)

    def _shown_remain_pct(self, slot: int, pct: int) -> int:
        """
        The remain_pct to publish for a held measurement, on a bay whose lane cannot answer for
        itself (see _lane_remain_pct: no tag nominal (a tagless bay, or one whose profile would not
        decode) or no lane).

        :param slot: 0-based AMS slot index
        :param pct: the held percent, as the AMS read it
        :return int: the percent to publish, 0..100
        """
        uid = str(self._slots[slot].get("rfid_uid") or "")
        return max(0, min(100, self._measure._remain_floor_pct(uid, pct)))

    def _lane_remain_pct(self, slot: Optional[int], sl: dict) -> Optional[int]:
        """
        The remain_pct a bay's lane stands for: its grams, read back through the capacity model
        (BambuSpoolman._pct_for, the inverse of _grams_for).

        :param slot: 0-based AMS slot index
        :param sl: the bay's published slot dict (its weight is the nominal)
        :return Optional[int]: 0..100, or None when the lane cannot say
        """
        lane = None if (self.pool
                        or slot is None) else self._lane_for_slot(slot)
        nominal = sl.get("weight") or 0
        if (lane is None
            or nominal <= 0):
            return None
        if (lane.weight or 0) <= 0:
            return 0
        return max(0, min(100, round(self._measure._pct_for(slot, lane, lane.weight, nominal))))

    def _bind_by_uid_bg(self, *args: Any, **kwargs: Any) -> None:
        """
        Delegate to the Spoolman helper when the unit has rfid: True.

        :param args: forwarded to the helper
        :param kwargs: forwarded to the helper
        """
        if self._spool is not None:
            self._spool._bind_by_uid_bg(*args, **kwargs)

    def _spoolman_sync(self, *args: Any, **kwargs: Any) -> None:
        """
        Delegate to the Spoolman helper when the unit has rfid: True.

        :param args: forwarded to the helper
        :param kwargs: forwarded to the helper
        """
        if self._spool is not None:
            self._spool._spoolman_sync(*args, **kwargs)

    def _apply_remain_weight(self, lane: Any, slot: int) -> None:
        """
        Settle what a measurement still owes this bay.

        :param lane: the lane mapped to the bay
        :param slot: 0-based AMS slot index
        """
        try:
            self._measure._apply_remain_weight(lane, slot)
        except Exception:
            self.logger.debug(f"{self.name}: owed measurement follow-up failed",
                              traceback=traceback.format_exc())

    def _adopt_measured_remain(self, slot: int, pct: int, source: str, seq: Any) -> bool:
        """
        Give a bay's lane what the AMS measured.

        :param slot: 0-based AMS slot index
        :param pct: the percent, as the AMS read it
        :param source: what produced it, for the log line
        :param seq: what tells this measurement from the one before it
        :return bool: True when it was taken, now or before
        """
        try:
            return self._measure._adopt_measured_remain(slot, pct, source, seq=seq)
        except Exception as e:
            # The raise can come after the lane was written.
            self.logger.warning(f"{self.name}: could not apply a measurement ({e}); the log has "
                                f"where it failed")
            self.logger.debug(f"{self.name}: measurement apply failed",
                              traceback=traceback.format_exc())
            return False

    def _drain_spool_summary(self, slot: int) -> None:
        """
        Say a bay's held summary once it can be told.

        :param slot: 0-based AMS slot index
        """
        try:
            self._measure._drain_spool_summary(slot)
        except Exception:
            self.logger.debug(f"{self.name}: spool summary failed",
                              traceback=traceback.format_exc())

    def _ack_faults(self) -> None:
        """
        Mark every fault the AMS has reported so far as already handled, so a later check cannot
        re-raise it.
        """
        if self._bridge is not None:
            self._fault_seen = self._bridge.last_fault(self.ams_index)[0]

    #: The longest a re-home gets to end the error state, in seconds. Its 0F/0E motion is ~3 s, and
    #: the bridge reports a new state once the unit has given it three times.
    REHOME_MAX_S = 8.0

    def _clear_latched_error(self, lane: Any, what: str) -> bool:
        """
        If the unit is sitting in its stalled/error state, run the printer's "Retry" reset (re-home)
        so the next command is not sent into a unit that has stopped listening.

        :param lane: Lane being unloaded, for the message
        :param what: Short description of what is about to be attempted
        :return bool: False only when the unit is latched AND the reset did not clear it; True
        otherwise (including when it was never latched)
        """
        if self._bridge is None:
            return True
        before = self._unit_state(self._bridge.latest_status())
        if before != self.AMS_STATE_STALLED:
            return True

        self.logger.debug(f"{self.name}: unit is latched in error (state "
                          f"{before}) before {what} for {lane.name}, re-homing to clear it first")
        self.rehome()
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + self.REHOME_MAX_S
        after: Optional[int] = before
        while (after == self.AMS_STATE_STALLED
               and reactor.monotonic() < deadline):
            reactor.pause(reactor.monotonic() + 0.1)
            after = self._unit_state(self._bridge.latest_status())
        if after == self.AMS_STATE_STALLED:
            self.logger.warning(f"{self.name}: {lane.name}, the unit would not "
                                f"leave its error state after a re-home, so it is jammed "
                                f"rather than merely latched. Not sending {what}.")
            return False
        self.logger.debug(f"{self.name}: {lane.name}, error cleared by the "
                          f"re-home (state {before} -> {after}), continuing with {what}")
        return True

    def _unload_ran_out(self, cur_lane: Any, cur_extruder: Any, refilled: bool,
                        gcmd: AFCGcmd) -> bool:
        """
        The unload of a lane that ran out, after the tip is cut or formed.

        :param cur_lane: the lane that ran out
        :param cur_extruder: its extruder
        :param refilled: True when its bay holds a new spool, which must not be pushed
        :param gcmd: command context the unload runs within
        :return bool: True; the toolhead side is done
        """
        afc = self.afc
        # A latched unit feeds nothing.
        self._clear_latched_error(cur_lane, "pushing the leftover out")
        self.set_feed_assist(cur_lane, not refilled)
        cur_lane.unsync_to_extruder(gcmd=gcmd)
        if cur_extruder.tool_stn_unload > 0:
            afc.move_e_pos(cur_extruder.tool_stn_unload * -1, cur_extruder.tool_unload_speed,
                           "STN unload", wait_tool=True)
        if refilled:
            self.logger.warning(f"{self.name}: {cur_lane.name} ran out and its bay already "
                                f"holds a new spool, so its leftover filament was neither "
                                f"reeled back nor pushed. Pull it out at the toolhead before "
                                f"the next load.")
        else:
            self.logger.warning(f"{self.name}: {cur_lane.name} ran out, so its leftover "
                                f"filament cannot be reeled back into the AMS. Skipped the AMS "
                                f"retract; the follower keeps pushing so the leftover can be "
                                f"pulled out of {cur_lane.name}'s path, until the hub sensor "
                                f"reads it gone, a spool goes into its bay, a lane on "
                                f"{self.name} loads, or AFC_BAMBU_FOLLOWER "
                                f"LANE={cur_lane.name} ENABLE=0.")
        if afc.post_unload_macro is not None:
            afc.run_script(afc.post_unload_macro, gcmd)
        cur_lane.set_tool_unloaded(normal_toolchange=True, gcmd=gcmd)
        cur_lane.status = AFCLaneState.NONE
        cur_lane.loaded_to_hub = False
        if self._is_virtual_hub(cur_lane):
            cur_lane._load_state = False
        if not refilled:
            self._start_runout_drain(cur_lane)
        afc.save_vars()
        return True

    def _retract_with_follower(self, cur_lane: Any, cur_extruder: Any) -> None:
        """
        Turn the extruder back while a BMCU's assist takes the filament up, and note how its
        odometer and buffer followed.

        :param cur_lane: the lane being unloaded
        :param cur_extruder: its extruder
        """
        if cur_extruder.tool_stn_unload <= 0:
            return
        afc = self.afc
        slot = self._slot_of(cur_lane)
        unit_id = mc_id_for_index(self.ams_index)
        frame = lane_status_frame(unit_id)
        reactor = afc.reactor
        levels: List[str] = []

        def note() -> None:
            """
            Keep the lane's odometer and buffer as the BMCU reads them now.
            """
            lanes = self._ask_bmcu(frame, lambda rx: lane_status_answer(rx, unit_id), 0.2)
            if (lanes is not None
                and slot is not None):
                levels.append(f"{lanes[slot].mm}:{lanes[slot].buffer}")

        note()
        end = (reactor.monotonic()
               + cur_extruder.tool_stn_unload / cur_extruder.tool_unload_speed)
        afc.move_e_pos(cur_extruder.tool_stn_unload * -1, cur_extruder.tool_unload_speed,
                       "STN unload", wait_tool=False)
        while reactor.monotonic() < end:
            note()
            reactor.pause(reactor.monotonic() + BMCU_STATUS_S)
        afc.toolhead.wait_moves()
        note()
        self.logger.debug(f"{self.name}: {cur_lane.name}'s follower over the extruder's "
                          f"{cur_extruder.tool_stn_unload:.0f}mm retract; mm:percent "
                          f"{' '.join(levels)}")

    def _start_toolhead_retract(self, cur_lane: Any, cur_extruder: Any) -> None:
        """
        Queue the toolhead retract that keeps the gears turning back while the unit reels.

        :param cur_lane: the lane being unloaded
        :param cur_extruder: its extruder
        """
        afc = self.afc
        if cur_extruder.tool_stn_unload <= 0:
            return
        # move_e_pos ignores its log_string.
        self.logger.debug(f"{self.name}: toolhead retract issued for "
                          f"{cur_lane.name}: {cur_extruder.tool_stn_unload:.0f}mm at "
                          f"{cur_extruder.tool_unload_speed:.0f}mm/s from E="
                          f"{afc.gcode_move.last_position[3]:.1f} "
                          f"(queued, overlaps the AMS reel)")
        afc.move_e_pos(cur_extruder.tool_stn_unload * -1, cur_extruder.tool_unload_speed,
                       "STN unload (concurrent with AMS reel)", wait_tool=False)

    def unit_unload_lane(self, cur_lane: Any, cur_extruder: Any, gcmd: AFCGcmd) -> bool:
        """
        Full toolhead unload for a stepperless Bambu AMS lane.

        :param cur_lane: Lane to unload
        :param cur_extruder: Extruder the lane is synced to (None uses the lane's)
        :param gcmd: command context the unload runs within
        :return bool: True on success, False on failure
        """
        afc = self.afc
        if cur_extruder is None:
            cur_extruder = cur_lane.extruder_obj
        # An earlier unload reeled this lane home and only the toolhead held on: the sensor decides.
        if self._reeled_home_lane == cur_lane.name:
            sensor = self._left_filament_at(cur_lane)
            if self._unload_left_filament(cur_lane):
                in_print = afc.function.in_print()
                afc.error.handle_lane_failure(
                    cur_lane, f"Unload: the AMS already "
                    f"reeled it home, but the {sensor} still sees "
                    f"filament. {self._clear_toolhead_hint(in_print)}", pause=in_print,
                    gcmd=gcmd)
                return False
            self.logger.debug(f"{self.name}: the {sensor} is clear and the "
                              f"AMS already reeled {cur_lane.name} home, so it is unloaded")
            return self._finish_unload(cur_lane, gcmd)
        if self._bridge is None:
            afc.error.handle_lane_failure(
                cur_lane, f"Unload failed: {self.name} is not connected to a BridgeBox. Check "
                f"serial_port in its section, then restart Klipper.",
                pause=afc.function.in_print(), gcmd=gcmd)
            return False

        # The AMS cannot reel back a run-out lane or one whose bay reads empty after a restart.
        runout_empty = (cur_lane.name in self._runout_empty
                        or self._bay_ran_out(cur_lane))
        refilled = self.lane_refilled(cur_lane)
        self._runout_empty.discard(cur_lane.name)
        cur_lane.status = AFCLaneState.TOOL_UNLOADING
        self._unload_in_progress = True
        # The stand-down is the explicit assist-off below.
        try:
            # do_tool_cut_tip_form gates on tool_cut/form_tip itself.
            afc.move_e_pos(-2, cur_extruder.tool_unload_speed, "Quick Pull", wait_tool=False)
            cur_lane.disable_buffer()
            cur_lane.sync_to_extruder(gcmd=gcmd)
            cur_lane.select_lane(gcmd=gcmd)
            # The assist takes up the tip-forming retracts.
            if not runout_empty:
                self._clear_latched_error(cur_lane, "tip forming")
                self.set_feed_assist(cur_lane, True)
            afc.do_tool_cut_tip_form(cur_lane, cur_extruder, gcmd=gcmd)

            if runout_empty:
                return self._unload_ran_out(cur_lane, cur_extruder, refilled, gcmd)

            # A unit still streaming mode 03 swallows the retract. A BMCU's motor holds still once
            # its assist is off, so its assist stays on until the gears have let go.
            bmcu = self._is_bmcu()
            if not bmcu:
                self.set_feed_assist(cur_lane, False)
                self.stop()
            cur_lane.unsync_to_extruder(gcmd=gcmd)

            # A latched unit takes up nothing, so the filament buckles at the bay entry.
            self._clear_latched_error(cur_lane, "the toolhead retract")

            # 1) Drive the tip fully out of the gears before the AMS reels.
            if (bmcu
                and pulls_home(self.fw_version, self.fw_model)):
                self._retract_with_follower(cur_lane, cur_extruder)
            elif cur_extruder.tool_stn_unload > 0:
                afc.move_e_pos(cur_extruder.tool_stn_unload * -1, cur_extruder.tool_unload_speed,
                               "STN unload", wait_tool=True)
            # 2) Reel while an async STN retract keeps the gears driving toward the AMS.
            retract_dist = self.afc_unload_bowden_length
            if bmcu:
                retract_dist = self._bmcu_pull_back_mm(retract_dist)
            # A BMCU is asked things first, and its assist goes on taking up filament meanwhile.
            if not bmcu:
                self._start_toolhead_retract(cur_lane, cur_extruder)
            # Anything past this is a fault this unload provoked.
            fault0 = self._ams_fault_seq()
            tray0 = self._tray_release_seq()
            # The unit can latch again during the STN retracts.
            self._clear_latched_error(cur_lane, "the unload retract")
            if self._is_lite():
                if not self._lite_unload_retract(cur_lane):
                    splitter = afcBambuAMS._splitter_switch(cur_lane)
                    if (splitter is not None
                        and not self._toolhead_sensor_triggered(cur_lane)):
                        stuck = (f"[AFC_hub {splitter.name}] at the splitter "
                                 f"still sees filament after {LITE_UNLOAD_MAX_S:.0f}s of AMS Lite "
                                 f"retract. An AMS Lite pulls back at most "
                                 f"{LITE_UNLOAD_GUARD_MM:.0f}mm, so that switch "
                                 f"has to sit closer than that to the "
                                 f"toolhead. Free it at the splitter")
                    else:
                        stuck = (f"the toolhead sensor still sees filament "
                                 f"after {LITE_UNLOAD_MAX_S:.0f}s of AMS Lite "
                                 f"retract. Free it at the toolhead")
                    msg = (f"Unload failed: {stuck}, then run "
                           f"{self.get_lane_reset_command(cur_lane, 0.0)}.")
                    afc.error.handle_lane_failure(cur_lane, msg, pause=afc.function.in_print(),
                                                  gcmd=gcmd)
                    return False
                return self._finish_unload(cur_lane, gcmd)

            def extruder_back() -> None:
                """
                End the assist, then turn the extruder back while the unit reels.
                """
                self.set_feed_assist(cur_lane, False)
                self.stop()
                self._start_toolhead_retract(cur_lane, cur_extruder)

            self._bmcu_clear_at = None
            home = (self._pull_home(cur_lane, self._unload_short_of(cur_lane), extruder_back)
                    if bmcu else None)
            if home is False:
                afc.error.handle_lane_failure(
                    cur_lane, f"Unload failed: the BMCU did not pull {cur_lane.name} back far "
                    f"enough. Pull the filament back to the BMCU by hand, then run "
                    f"{self.get_lane_reset_command(cur_lane, 0.0)}.",
                    pause=afc.function.in_print(), gcmd=gcmd)
                return False
            if home:
                if not self._clear_splitter(cur_lane, extruder_back, gcmd):
                    return False
                return self._finish_unload(cur_lane, gcmd)
            pulled = self._set_pull_back(retract_dist)
            if bmcu:
                extruder_back()
            # A BMCU is followed by its odometer.
            own_length = (bmcu
                          and pulled is None)
            odom0 = self._feed_odom_mm(cur_lane) if bmcu else None
            # A BMCU pulls back slower than the usual ceiling allows, and kicking it mid pull back
            # sends the filament forward again.
            wait_max = MOVE_DEADLINE_MAX_S
            if pulled:
                wait_max = max(wait_max, pulled / PULL_BACK_MMPS + PULL_BACK_MARGIN_S)
            if own_length:
                # It pulls back the length its firmware was built with, once, and only a lane it
                # holds selected.
                self.select_lane(cur_lane, gcmd=gcmd)
            self.retract(cur_lane, retract_dist)
            # The sensor check below decides whether the filament is home.
            by_odom = (own_length
                       or odom0 is not None)
            if by_odom:
                back = self._wait_bmcu_pull_back(cur_lane, wait_max)
                if (own_length
                    and back is not None
                    and (slot := self._slot_of(cur_lane)) is not None):
                    self._bmcu_parked[slot] = back
                    self._bmcu_unsure.discard(slot)
                    self._keep_set_pull(cur_lane, back)
                if (pulled
                    and back is not None
                    and back < BMCU_PULL_SHARE * pulled
                    and not self._load_ends_at_sensor(cur_lane)):
                    # No sensor can say the filament is out, so a short pull back is a failure.
                    afc.error.handle_lane_failure(
                        cur_lane, f"Unload failed: the BMCU pulled {cur_lane.name} back only "
                        f"{back:.0f} of {pulled:.0f}mm. Pull the filament back to the BMCU by "
                        f"hand, then run {self.get_lane_reset_command(cur_lane, 0.0)}.",
                        pause=afc.function.in_print(), gcmd=gcmd)
                    return False
            else:
                self._wait_move(retract_dist, fault_mark=fault0, accept_switch_finish=True,
                                accept_tray_release=self._slot_of(cur_lane), max_s=wait_max)

            latched = None
            sensor = self._left_filament_at(cur_lane)
            cleared = not self._unload_left_filament(cur_lane)
            for attempt in range(1, UNLOAD_KICKS + 1):
                if cleared:
                    break
                # Only once the sensor says something is wrong: a lone stall mid-reel is ordinary.
                latched = self._ams_fault_since(fault0)
                if latched:
                    break
                # "retracting" = reeling.
                ams_state = self._slots[self._slot_of(cur_lane)].get("state", "?")
                self.logger.debug(f"{self.name}: {sensor} still sees "
                                  f"filament after retract for {cur_lane.name} (AMS slot "
                                  f"state: {ams_state}), re-kicking (stop/select/retract, "
                                  f"attempt {attempt})")
                self.stop()
                # Each command to a latched unit would wait out its deadline.
                if not self._clear_latched_error(cur_lane, f"re-kick {attempt}"):
                    break
                self.select_lane(cur_lane, gcmd=gcmd)
                self.retract(cur_lane, retract_dist)
                if by_odom:
                    self._wait_bmcu_pull_back(cur_lane, wait_max)
                else:
                    self._wait_move(retract_dist, fault_mark=fault0, accept_switch_finish=True,
                                    accept_tray_release=self._slot_of(cur_lane), max_s=wait_max)
                cleared = not self._unload_left_filament(cur_lane)
            if not cleared:
                if latched:
                    # A latched unit polls a retract it will never finish.
                    self.stop()
                    # "Gripped at the toolhead" and "stalled reeling home" need different fixes.
                    if self._unload_left_filament(cur_lane):
                        msg = (f"Unload failed: the AMS gave up reeling it "
                               f"back and latched, the filament is still "
                               f"gripped at the toolhead. Free it by hand "
                               f"(heat, then retract), then run "
                               f"{self.get_lane_reset_command(cur_lane, 0.0)}"
                               f".\nAMS said: {_fault_reason(latched)}")
                    else:
                        msg = (f"Unload failed: the filament cleared the "
                               f"toolhead but the AMS latched before reeling "
                               f"it home, the tip is stranded in the bowden. Run "
                               f"{self.get_lane_reset_command(cur_lane, 0.0)}"
                               f" then LANE_UNLOAD to finish the reel.\n"
                               f"AMS said: {_fault_reason(latched)}")
                elif self._tray_released_since(tray0, cur_lane):
                    # A piece is left in the toolhead or the sensor is stuck.
                    self._reeled_home_lane = cur_lane.name
                    if afcBambuAMS._buffer_is_toolhead_sensor(cur_lane):
                        then = ("resume" if afc.function.in_print()
                                else "run the unload again")
                        msg = (f"Unload: the AMS "
                               f"says it reeled it home, but the bay's hub "
                               f"sensor still sees filament, so it never left "
                               f"the path (the buffer standing in for the "
                               f"toolhead sensor cannot tell). Pull it back "
                               f"to the bay by hand, then {then}.")
                    else:
                        msg = (f"Unload: the AMS "
                               f"reeled it home, but the toolhead sensor still "
                               f"sees filament, so a piece is left in the "
                               f"toolhead or the sensor is stuck. "
                               f"{self._clear_toolhead_hint(afc.function.in_print())}")
                else:
                    msg = (f"Unload failed: "
                           f"filament still at the {sensor} after "
                           f"retract retries, and the AMS did not report "
                           f"reeling it home. Check that nothing holds it at the toolhead, then "
                           f"run {self.get_lane_reset_command(cur_lane, 0.0)}.")
                afc.error.handle_lane_failure(cur_lane, msg, pause=afc.function.in_print(),
                                              gcmd=gcmd)
                return False
            # Or the unit answers "there is no tray" at ~2 Hz for ~34 s.
            self.stop()
            # A set length is made for a combiner near the toolhead, so it ends the unload wherever
            # it leaves the filament.
            if (bmcu
                and not own_length
                and self._bmcu_left_behind(cur_lane, gcmd)):
                return False
            return self._finish_unload(cur_lane, gcmd)
        except Exception as e:
            self.logger.debug(f"{self.name}: the unload of {cur_lane.name}",
                              traceback=traceback.format_exc())
            afc.error.handle_lane_failure(cur_lane,
                                          f"Unload failed: {e}",
                                          pause=afc.function.in_print(),
                                          gcmd=gcmd)
            return False
        finally:
            self._unload_in_progress = False

    @staticmethod
    def _clear_toolhead_hint(in_print: bool) -> str:
        """
        What to do after an unload the toolhead sensor held up.

        :param in_print: whether the failure pauses a print
        :return str: the closing sentence of the failure message
        """
        if in_print:
            return "Clear the toolhead, then resume."
        return "Clear the toolhead, then run the unload again."

    def _finish_unload(self, cur_lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Close out an unload whose filament has left the toolhead.

        :param cur_lane: the lane unloaded
        :param gcmd: command context the post-unload macro runs through
        :return bool: True
        """
        afc = self.afc
        if afc.post_unload_macro is not None:
            afc.run_script(afc.post_unload_macro, gcmd)

        if self._reeled_home_lane == cur_lane.name:
            self._reeled_home_lane = None
        cur_lane.set_tool_unloaded(normal_toolchange=True, gcmd=gcmd)
        cur_lane.status = AFCLaneState.NONE
        cur_lane.loaded_to_hub = True
        # So a toolchange does not bail "hub not clear" before the next poll.
        if self._is_virtual_hub(cur_lane):
            cur_lane._load_state = not self._wait_hub_clear(cur_lane)
        afc.save_vars()
        return True

    def _lite_unload_retract(self, cur_lane: Any) -> bool:
        """
        Pull an AMS Lite lane just clear of the splitter, then let go.

        :param cur_lane: the lane being unloaded
        :return bool: True once the sensors cleared and the distance past them ran
        """
        reactor = self.afc.reactor
        past = self.unload_past_sensor
        splitter = afcBambuAMS._splitter_switch(cur_lane)
        # The size only bounds the bridge's runaway guard.
        self.retract(cur_lane, LITE_UNLOAD_GUARD_MM)
        deadline = reactor.monotonic() + LITE_UNLOAD_MAX_S
        sensor = cur_lane.extruder_obj.has_toolhead_sensor
        at_head = sensor
        clear_t: Optional[float] = None
        clear_odom: Optional[float] = None
        try:
            while True:
                now = reactor.monotonic()
                if clear_t is None:
                    if (at_head
                        and not self._toolhead_sensor_triggered(cur_lane)):
                        at_head = False
                        if splitter is not None:
                            self.logger.debug(f"{self.name}: {cur_lane.name} "
                                              f"cleared the toolhead sensor; on to the "
                                              f"splitter switch {splitter.name}")
                    if (not at_head
                        and (splitter is None
                             or not splitter.state)):
                        clear_t = now
                        clear_odom = self._odom_now_mm()
                        if splitter is not None:
                            last = f"the splitter switch {splitter.name}"
                        elif sensor:
                            last = "the toolhead sensor"
                        else:
                            last = "the extruder"
                        self.logger.debug(f"{self.name}: {cur_lane.name} cleared "
                                          f"{last}; {past:.0f}mm more")
                    elif now >= deadline:
                        return False
                    elif (self._unit_state(self._bridge.latest_status()
                                           if self._bridge else None)
                          == afcBambuAMS.AMS_STATE_STALLED):
                        where = ("the toolhead sensor" if at_head
                                 else f"the splitter switch {splitter.name}")
                        self.logger.warning(f"{self.name}: the AMS Lite stalled "
                                            f"retracting {cur_lane.name} before it cleared {where}")
                        return False
                if clear_t is not None:
                    odom = self._odom_now_mm()
                    if (clear_odom is not None
                        and odom is not None):
                        if abs(odom - clear_odom) >= past:
                            return True
                    elif now - clear_t >= past / LITE_MMPS:
                        return True
                    # A unit that stops short (the holder is full) ends it.
                    if now - clear_t >= 2.0 * past / LITE_MMPS + 2.0:
                        return True
                reactor.pause(now + 0.05)
        finally:
            self.stop()

    def prep_load(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        No-op: the AMS drives filament to its bay itself; presence is read from the bridge status
        rather than a prep move.

        :param lane: The lane being prepped (unused)
        :param gcmd: command context of the prep (unused)
        """
        return

    def prep_post_load(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Latch a present spool as staged-at-hub after a successful prep, and ARM the follower for a
        lane already threaded to the toolhead.

        :param lane: The lane just prepped
        :param gcmd: command context the lane select runs through
        """
        slot = self._slot_of(lane)
        info = self._slots[slot] if slot is not None else {}
        if info.get("present"):
            lane.loaded_to_hub = True
        if (lane.tool_loaded
            and self._bridge is not None
            and slot is not None):
            self.logger.debug(f"{self.name}: {lane.name} tool-loaded at prep, "
                              f"engaging follower")
            self._engage_follower(lane, gcmd)

    def get_lane_reset_command(self, lane: Any, dis: float) -> str:
        """
        Return the gcode AFC_LANE_RESET / AFC_RESET should run to reset this lane.

        :param lane: Lane to reset
        :param dis: Reset distance (unused; the recover reels the full path)
        :return str: the AFC_BAMBU_RECOVER command for this unit and lane
        """
        return f"AFC_BAMBU_RECOVER UNIT={self.name} LANE={lane.name}"

    #: Odometer path bounds in mm.
    ODOM_PATH_MIN_MM = 300.0
    ODOM_PATH_MAX_MM = 8000.0

    def _odom_now_mm(self) -> Optional[float]:
        """
        This unit's odometer position in mm, from the binary status frame.

        :return float: position in mm, or None if the unit has not reported one
        """
        latest = self._bridge.latest_status() if self._bridge else None
        odom = (self._unit_entry(latest) or {}).get("odom")
        return None if odom in (None, -1) else float(odom)

    def _feed_odom_mm(self, lane: Any) -> Optional[float]:
        """
        How far along its path this unit has fed a lane, in mm. An AMS Lite and a BMCU report the
        odometer of the lane they have selected, so theirs reads only while the lane is selected.

        :param lane: the lane being fed
        :return float: the position in mm, or None if there is none to read
        """
        odom = self._odom_now_mm()
        bmcu = self._is_bmcu()
        if (odom is None
            or not (bmcu
                    or self._is_lite())):
            return odom
        slot = self._slot_of(lane)
        unit = self._unit_entry(self._bridge.latest_status()) or {}
        if (slot is None
            or unit.get("seltray") != slot):
            return None
        return odom if bmcu else -odom

    def _heard_s(self) -> float:
        """
        How long the bridge has been heard so far, for how long a wheel has stood still.

        :return float: seconds, 0 without a bridge
        """
        return 0.0 if self._bridge is None else self._bridge.heard_s()

    def _wait_pull_back_step(self, lane: Any, max_s: float = BMCU_STEP_MAX_S,
                             start_s: float = BMCU_STEP_START_S
                             ) -> Tuple[Optional[float], Optional[float], Optional[float]]:
        """
        Wait out one of a BMCU's own pull backs by its odometer. The bridge reads it only while the
        lane is moved, so its first readings can still climb by what the extruder drew before.

        :param lane: the lane pulling back
        :param max_s: the longest the pull back may run, in s
        :param start_s: how long it may take to start moving, in s
        :return tuple: (where it began, furthest point back, where it ended) in odometer mm, each
        None when the odometer cannot be read
        """
        reactor = self.afc.reactor
        now = reactor.monotonic()
        end = now + max_s
        top = ref = low = last = self._feed_odom_mm(lane)
        since, moved = self._heard_s(), False
        while now < end:
            reactor.pause(now + 0.1)
            now = reactor.monotonic()
            heard = self._heard_s()
            pos = self._feed_odom_mm(lane)
            if pos is None:
                continue
            if (top is None
                or (not moved
                    and pos > top)):
                top = ref = low = pos
            last, low = pos, min(low, pos)
            if last - low > BMCU_STEP_FORWARD_MM:
                # Pulled past its own lane switch, it feeds forward to find the filament again.
                break
            if abs(pos - ref) > BMCU_PRESS_STILL_MM:
                ref, since, moved = pos, heard, True
            elif heard - since >= (BMCU_STEP_STILL_S if moved else start_s):
                break
        return top, low, last

    def _wait_bmcu_pull_back(self, lane: Any, max_s: float) -> Optional[float]:
        """
        Wait out the pull back of a BMCU that took the unload length, until its odometer stops.

        :param lane: the lane being unloaded, its pull back already sent
        :param max_s: the longest the pull back may run, in s
        :return float: how far it pulled back in mm, or None when its odometer cannot be read
        """
        top, low, _ = self._wait_pull_back_step(lane, max_s=max_s, start_s=BMCU_PULL_START_S)
        if (top is None
            or low is None):
            return None
        self.logger.debug(f"{self.name}: {lane.name} pulled back {top - low:.0f}mm")
        return top - low

    def set_pull_back_mm(self) -> Optional[float]:
        """
        How far this unit pulls back at once, when it is a BMCU whose firmware sets that. It does
        not report the length, so it is what its last unload measured.

        :return float: the length in mm, or None on any other unit or before it was measured
        """
        if (self._bmcu_set_pull is None
            or not self._is_bmcu()
            or takes_pull_back(self.fw_version, self.fw_model)):
            return None
        return round(self._bmcu_set_pull, 1)

    def _keep_set_pull(self, lane: Any, mm: float) -> None:
        """
        Keep how far a BMCU with a set pull back pulled an unloaded lane back, and save it for the
        next start. Warns when that is new and leaves filament in a switch at the splitter.

        :param lane: the lane that was unloaded
        :param mm: how far it pulled back
        """
        was = self._bmcu_set_pull
        if (takes_pull_back(self.fw_version, self.fw_model)
            or mm < BMCU_STEP_MIN_MM
            or (was is not None
                and abs(mm - was) <= BMCU_SET_PULL_SAME_MM)):
            return
        self._bmcu_set_pull = mm
        self.logger.info(f"{self.name}: this BMCU pulls back {mm:.0f}mm on an unload, as its "
                         f"firmware sets")
        master = self._master
        if master is not None:
            master.save_pull_back(self, round(mm, 1))
        where = self._splitter_holds(lane)
        if where:
            self.logger.warning(f"{self.name}: {mm:.0f}mm does not clear the splitter: {where} "
                                f"still sees {lane.name}. No other lane can pass there until "
                                f"LANE_UNLOAD LANE={lane.name}. BMCU firmware that pulls back "
                                f"farther clears it.")

    def _pull_back_in_steps(self, lane: Any, want: float, gcmd: AFCGcmd) -> float:
        """
        Pull a BMCU's lane back ``want`` mm through as many of its own pull backs as that takes,
        for a BMCU that pulls back a fixed length of its own.

        :param lane: the lane to pull back
        :param want: the unload length in mm
        :param gcmd: command context the lane select runs through
        :return float: how far it pulled back, in mm
        """
        got, ignored = 0.0, False
        start = back = self._feed_odom_mm(lane)
        for step in range(1, BMCU_STEPS_MAX + 1):
            if step > 1:
                self.logger.debug(f"{self.name}: {lane.name} pulled back {got:.0f} of "
                                  f"{want:.0f}mm; asking the BMCU for the rest (pull back "
                                  f"{step})")
            # It ignores a pull back of a lane it does not hold selected.
            self.select_lane(lane, gcmd=gcmd)
            self.retract(lane, want - got)
            # It runs its own length, so it is waited for until it stops: asked again before that,
            # it would start over.
            top, low, last = self._wait_pull_back_step(
                lane, max_s=max(BMCU_STEP_MAX_S, want / PULL_BACK_MMPS + PULL_BACK_MARGIN_S))
            if (top is None
                or low is None
                or last is None):
                self.logger.debug(f"{self.name}: no odometer to read while {lane.name} pulled "
                                  f"back; taking it as {got:.0f}mm")
                return got
            if (start is None
                or back is None
                or step == 1):
                start = back = top if start is None else max(start, top)
            gained, back = back - low, min(back, low)
            if (gained >= BMCU_STEP_MIN_MM
                and self._bmcu_set_pull is None):
                self._bmcu_set_pull = gained
            got = start - back
            if last - low > BMCU_STEP_FORWARD_MM:
                self.logger.warning(f"{self.name}: the BMCU fed {lane.name} forward again after "
                                    f"pulling it back {got:.0f}mm. BridgeBox firmware AFC-3.05 "
                                    f"or later stops that.")
                return got
            if got + max(BMCU_STEP_MIN_MM, gained) > want:
                # One more would pull back past the length, and past home it lets the filament go.
                break
            if gained < BMCU_STEP_MIN_MM:
                if ignored:
                    self.logger.debug(f"{self.name}: {lane.name} pulled back {got:.0f}mm, to the "
                                      f"BMCU's own lane sensor")
                    return got
                # Its select or its pull back can be lost on the bus, which looks the same.
            ignored = gained < BMCU_STEP_MIN_MM
        self.logger.debug(f"{self.name}: {lane.name} pulled back {got:.0f} of {want:.0f}mm in "
                          f"{step} pull back(s)")
        return got

    def _press_to_gears(self, lane: Any) -> Optional[float]:
        """
        Keep a BMCU's feed running past the toolhead sensor until it stops on its own buffer, so the
        filament is pressed into the extruder gears before they turn.

        :param lane: the lane being loaded
        :return float: how far it fed past the sensor in mm, or None when its odometer cannot be
        read
        """
        reactor = self.afc.reactor
        start = self._feed_odom_mm(lane)
        if start is None:
            return None
        now = reactor.monotonic()
        end = now + BMCU_PRESS_MAX_S
        top, still_since = start, now
        why = f"after {BMCU_PRESS_MAX_S:.0f}s"
        while now < end:
            reactor.pause(now + 0.1)
            now = reactor.monotonic()
            pos = self._feed_odom_mm(lane)
            if pos is None:
                continue
            if pos - start >= BMCU_PRESS_MAX_MM:
                top, why = pos, f"at the {BMCU_PRESS_MAX_MM:.0f}mm limit"
                break
            if pos > top + BMCU_PRESS_STILL_MM:
                top, still_since = pos, now
            elif now - still_since >= BMCU_PRESS_STILL_S:
                why = "on its own buffer"
                break
        fed = top - start
        self.logger.debug(f"{self.name}: {lane.name} pressed {fed:.0f}mm past the toolhead sensor, "
                          f"stopped {why}")
        return fed

    def _hold_odom_start(self, lane: Any) -> None:
        """
        Take the odometer a load starts from. A BMCU's is left to the feed loop, because the bridge
        keeps the last reading it had, even one from before the BMCU restarted.

        :param lane: the lane being loaded
        """
        pos = self._feed_odom_mm(lane)
        if self._is_bmcu():
            self._load_odom_held, self._load_odom_start = pos, None
        else:
            self._load_odom_held, self._load_odom_start = None, pos

    def _take_odom_start(self, lane: Any) -> None:
        """
        Take the odometer a BMCU's feed starts from, once: it reads its odometer when it selects
        the lane and answers this feed, so that is its first reading other than the one held at
        the start.

        :param lane: the lane being fed
        """
        if (self._load_odom_start is None
            and self._is_bmcu()):
            pos = self._feed_odom_mm(lane)
            if pos != self._load_odom_held:
                self._load_odom_start = pos

    def _load_fed_mm(self, lane: Any) -> Optional[float]:
        """
        How far the current load has fed a lane so far, in mm.

        :param lane: the lane being loaded
        :return float: the distance, or None while either end is unknown
        """
        now = self._feed_odom_mm(lane)
        if self._load_odom_start is None:
            if not self._is_bmcu():
                # The feed loop takes a BMCU's (see _hold_odom_start).
                self._load_odom_start = now
            return None
        if now is None:
            return None
        return now - self._load_odom_start

    def _dw_len_str(self) -> str:
        """
        This unit's last end-of-feed length and sample count, for diagnostics.

        :return str: "3661mm n=2", or "None" if it has never said one
        """
        if self._bridge is None:
            return "None"
        mm, n, _addr = self._bridge.dw_len(self.ams_index)
        return f"{mm:.0f}mm n={n}" if mm else "None"

    def _dw_len_mm(self) -> Optional[float]:
        """
        This unit's PTFE path from its own end-of-feed length, in mm.

        :return float: path length in mm, or None
        """
        if self._bridge is None:
            return None
        mm, _n, addr = self._bridge.dw_len(self.ams_index)
        if (not mm
            or (addr
                and self.dry_dev_addr
                and addr != self.dry_dev_addr)):
            return None
        if not (self.ODOM_PATH_MIN_MM <= mm <= self.ODOM_PATH_MAX_MM):
            return None
        return float(mm)

    def _path_measurement(self) -> tuple:
        """
        This unit's own PTFE length, from whichever source this unit provides.

        :return tuple: (mm, source) or (None, "")
        """
        mm = self._measure_path_from_odom()
        if mm is not None:
            return mm, "odometer"
        mm = self._dw_len_mm()
        if mm is not None:
            return mm, "dw_len"
        mm = self.measured_path_mm()
        if mm is not None:
            return mm, "tube_len"
        return None, ""

    def keep_path(self, load: float, unload: float) -> None:
        """
        Take a path length for loading and one for unloading, and save both as the learned
        ones.

        :param load: afc_bowden_length in mm
        :param unload: afc_unload_bowden_length in mm
        """
        self.afc_bowden_length = load
        self.afc_unload_bowden_length = unload
        master = self._master
        if master is not None:
            master.persist_learned(self.name, "afc_bowden_length", round(load, 1))
            master.persist_learned(self.name, "afc_unload_bowden_length", round(unload, 1))

    def measured_path_mm(self) -> Optional[float]:
        """
        This unit's PTFE path length as the AMS itself measured it, in mm.

        :return Optional[float]: measured path in mm, or None
        """
        br = self._bridge
        if br is None:
            return None
        # By unit first: an AMS 1 and AMS 2 Pro share 0x0700.
        return br.tube_len(self.dry_dev_addr, unit=self.ams_index)

    def _measure_path_from_odom(self) -> Optional[float]:
        """
        The bay-to-toolhead-sensor distance this load just traveled, in mm.

        :return float: the measured distance in mm, or None if either end of the delta is missing or
        the result is outside ODOM_PATH_MIN/MAX_MM
        """
        a = self._load_odom_start
        b = self._load_odom_at_sensor
        if (a is None
            or b is None):
            return None
        lite = self._is_lite()
        # A BMCU's odometer counts from power on, where an AMS's reads 0 with the filament home.
        bmcu = self._is_bmcu()
        if (bmcu
            and (b >= BMCU_ODOM_TRUST_MM
                 or self._bmcu_load_out is None)):
            return None
        span = b - a if (lite
                         or bmcu) else b
        if bmcu:
            # The path is the whole way from its home.
            span += self._bmcu_load_out or 0.0
        low = self.ODOM_PATH_MIN_MM
        if lite:
            low += self.unload_past_sensor
        if not (low <= span <= self.ODOM_PATH_MAX_MM):
            return None
        return span

    def _adopt_measured_path(self, measured: Optional[float] = None, source: str = "",
                             update: bool = False) -> None:
        """
        Adopt the AMS's own path measurement as afc_bowden_length, in memory.

        :param measured: length in mm to adopt; None looks one up
        :param source: short label for where the figure came from, for the log
        :param update: True at the end of a completed load: look again even after a figure was
        adopted this claim
        """
        if self._path_adopted:
            if (not update
                or not (self._load_full_path
                        or self._is_bmcu())):
                return
        if (measured is None
            and self._path_wait_load):
            return
        if measured is None:
            measured, source = self._path_measurement()
        if measured is None:
            # Not warned about: the path length is advisory.
            return  # the default stands
        if (self._is_bmcu()
            and not takes_pull_back(self.fw_version, self.fw_model)):
            # Its unload leaves the tip a set length back, so only a load from home is the whole
            # path. A shorter one would end the next load from home too early.
            if not self._bmcu_from_home:
                return
        old = self.afc_bowden_length
        if abs(measured - old) < PATH_ADOPT_TOLERANCE_MM:
            self._path_adopted = True
            return
        if (self._is_bmcu()
            and measured < old
            and old != DEFAULT_BOWDEN_MM):
            # A BMCU's load starts wherever the last unload left the tip, so a shorter one is not
            # the whole path, and unloading by it would leave the tip further out each time.
            self.logger.debug(f"{self.name}: this load was {measured:.0f}mm; keeping the "
                              f"{old:.0f}mm path")
            return
        self._path_adopted = True
        follow_unload = (self.afc_unload_bowden_length == old)
        self.afc_bowden_length = measured
        if follow_unload:
            self.afc_unload_bowden_length = measured
        # Through the master, never ConfigRewrite.
        saved = False
        master = self._master
        if master is not None:
            saved = master.persist_learned(self.name, "afc_bowden_length", round(measured, 1))
            if follow_unload:
                master.persist_learned(self.name, "afc_unload_bowden_length", round(measured, 1))
        routine_info(self.logger, f"{self.name}: the AMS measured its own filament path at "
                                  f"{measured:.0f}mm (was {old:.0f}mm)"
                                  f"{' via ' + source if source else ''}. Adopting it"
                                  f"{' and saving it' if saved else ' for this session'} -- this "
                                  f"sizes the load give-up deadline.")

    def _eject_distance(self) -> float:
        """
        How far to command the eject retract.

        :return float: distance in mm
        """
        configured = (self.afc_unload_bowden_length + DIST_HUB_MM
                      + self.eject_buffer)
        measured = self.measured_path_mm()
        if measured is None:
            return configured
        return max(configured, measured + self.eject_buffer)

    def _eject_set_pull(self, lane: Any, dist: float, gcmd: AFCGcmd) -> bool:
        """
        Eject a lane of a BMCU with a set pull back. Its firmware stops only once the filament has
        left it, so this goes by where the tip is and ends less than one pull back from home.

        :param lane: the lane to eject
        :param dist: the length to pull back while the path is not known
        :param gcmd: command context the lane select runs through
        :return bool: True when the filament is back, or was
        """
        slot = self._slot_of(lane)
        if (slot is None
            or not (self._slots[slot] or {}).get("present")):
            # Its spool is out. Until a pull back it holds the lane, and takes no new spool in.
            self.select_lane(lane, gcmd=gcmd)
            self.retract(lane, dist)
            self._wait_pull_back_step(lane)
            return True
        path = self.afc_bowden_length
        parked = 0.0 if lane.tool_loaded else self._bmcu_parked.get(slot)
        if (parked is None
            and slot not in self._bmcu_unsure):
            # Staged, and since then moved only as far as this.
            out = self._staged_out(slot)
            if out < max(self._bmcu_set_pull or 0.0, BMCU_STEP_MIN_MM):
                return True
            got = self._pull_back_in_steps(lane, out, gcmd)
            self._bmcu_out[slot] = max(0.0, out - got)
            return got > 0
        known = path != DEFAULT_BOWDEN_MM
        if known:
            dist = path - (parked or 0.0)
            if dist < max(self._bmcu_set_pull or 0.0, BMCU_STEP_MIN_MM):
                return True
        got = self._pull_back_in_steps(lane, dist, gcmd)
        if known:
            self._bmcu_parked[slot] = (parked or 0.0) + got
            self._bmcu_unsure.discard(slot)
        return got > 0

    def eject_lane(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Reel a lane's filament fully back into the AMS bay via the bridge.

        :param lane: The lane to eject
        :param gcmd: command context the lane select runs through
        :return bool: True if the AMS reported the reel-back complete
        """
        if self._bridge is None:
            self.logger.warning(f"{self.name}: BridgeBox not connected, cannot eject "
                                f"{lane.name}")
            return False
        if self._is_lite():
            # Its spring-loaded holder cannot take the tube back, so the filament comes out by hand.
            self._lite_release()
            self.logger.info(f"{self.name}: an AMS Lite cannot reel "
                             f"{lane.name} back to its spool. It is "
                             f"released: pull the filament out at the AMS Lite.")
            lane.loaded_to_hub = False
            if self._is_virtual_hub(lane):
                lane._load_state = False
            return True
        ran_out = (lane.name in self._runout_empty
                   and not lane.tool_loaded
                   and not self.lane_refilled(lane))
        if (ran_out
            and not self._is_bmcu()):
            # Its tail was printed, so there is nothing to reel back.
            return True
        # Works whatever the lane's error state, so a stuck load can be recovered.
        done = False
        self._unload_in_progress = True
        try:
            self.stop()
            set_pull = (self._is_bmcu()
                        and not takes_pull_back(self.fw_version, self.fw_model))
            if not set_pull:
                self.select_lane(lane, gcmd=gcmd)
            dist = self._eject_distance()
            # A failed load can have fed more than the path is long. After a print a boxed unit's
            # odometer also holds what the extruder drew.
            out = 0.0 if self._is_bmcu() else min(self._odom_now_mm() or 0.0, BOXED_FEED_MAX_MM)
            wait_max = RETRACT_MAX_S if out > dist else MOVE_DEADLINE_MAX_S
            dist = max(dist, out)
            # A BMCU pulls back that far or until its own lane switch clears.
            fault0 = self._ams_fault_seq()
            home = self._pull_home(lane, take_out=True)
            pulled = odom0 = None
            if (home is None
                and not set_pull):
                pulled = self._set_pull_back(dist)
                set_pull = (self._is_bmcu()
                            and pulled is None)
                if not set_pull:
                    odom0 = self._feed_odom_mm(lane) if self._is_bmcu() else None
                    self.retract(lane, dist)
            if home is not None:
                finished = home
            elif set_pull:
                finished = self._eject_set_pull(lane, dist, gcmd)
            elif odom0 is not None:
                # It says nothing when its pull back ends.
                self._wait_bmcu_pull_back(lane, pulled / PULL_BACK_MMPS + PULL_BACK_MARGIN_S)
                finished = True
            else:
                # A unit that narrates no end of its reel shows it in its status frame, as an
                # unload reads it. Pulled on past that end it faults, and the next unit's feed is
                # refused.
                slot: Optional[int] = None
                if not self._bridge.narrates_tray(self.ams_index):
                    slot = self._slot_of(lane)
                finished = self._wait_move(dist, fault_mark=fault0, accept_tray_release=slot,
                                           max_s=wait_max)
            self.stop()
            # The follower tick's fault check is muted while _unload_in_progress.
            latched = self._ams_fault_since(fault0)
            if latched:
                self.logger.warning(f"{self.name}: "
                                    f"{lane.name} could not be reeled back "
                                    f"-- the AMS gave up and latched. The filament is still "
                                    f"out of the bay; free it by hand before loading this lane "
                                    f"again.\nAMS said: {_fault_reason(latched)}")
            elif (not finished
                  and not ran_out):
                # _wait_move may return on its deadline short of the bay, and a BMCU's pull back is
                # ended when its gear slips.
                self.logger.warning(f"{self.name}: "
                                    f"{lane.name} eject ended "
                                    f"without the AMS's own completion report -- the "
                                    f"filament may not be fully back in the bay. Check the "
                                    f"bay before loading it again.")
            else:
                done = True
        finally:
            self._unload_in_progress = False
        self._bmcu_held.discard(self._slot_of(lane))
        lane.loaded_to_hub = False
        if self._is_virtual_hub(lane):
            lane._load_state = False
        return done

    def _reel_back_fed(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Reel a lane back to its bay right after its feed was stopped. A unit that is still ending
        that feed, or latched in its error state by it, ignores a pull back.

        :param lane: the lane that was fed
        :param gcmd: command context the lane select runs through
        :return bool: True if the AMS reported the reel-back complete
        """
        if not self._is_lite():
            self._wait_feed_stopped()
            if not self._clear_latched_error(lane, "the reel-back"):
                return False
        return self.eject_lane(lane, gcmd)

    def _bmcu_moved(self, slot: int, mm: float) -> None:
        """
        Keep where a BMCU's lane is after a move that is neither a load nor an unload.

        :param slot: the lane's slot, 0-based
        :param mm: how far it moved toward the toolhead, less than 0 for back
        """
        if slot in self._bmcu_parked:
            # Kept as how far back from the toolhead it is.
            self._bmcu_parked[slot] = max(0.0, self._bmcu_parked[slot] - mm)
        else:
            self._bmcu_out[slot] = self._staged_out(slot) + mm

    def _ready_bmcu(self, lane: Any, gcmd: AFCGcmd) -> None:
        """
        Have a BMCU bring a lane to where a load of it begins, before a feed that is no load.

        :param lane: the lane to feed
        :param gcmd: command context the lane select runs through
        """
        self._load_in_progress = True
        try:
            self._stage_again(lane, gcmd)
            self._wait_staged(lane)
        finally:
            self._load_in_progress = False

    def _bmcu_feed_back(self, lane: Any, slot: int, sure: bool, gcmd: AFCGcmd) -> None:
        """
        Pull a BMCU's lane back as far as a feed took it, and keep where that leaves it. Warns
        when its filament may still be out in the tube.

        :param lane: the lane that was fed, its feed stopped
        :param slot: the lane's slot, 0-based
        :param sure: whether it was known where the feed began
        :param gcmd: command context the lane select runs through
        """
        self._unload_in_progress = True
        try:
            back = self._reel_back_bmcu(lane, gcmd)
        finally:
            self._unload_in_progress = False
        # One that pulls a lane home has staged it there again.
        homes = pulls_home(self.fw_version, self.fw_model)
        left = None if homes else self._load_fed_mm(lane)
        if (not back
            or (left is None
                and not homes)):
            self.logger.warning(f"{self.name}: the BMCU may not have pulled {lane.name} all the "
                                f"way back, so its filament can still be out in the tube. Run "
                                f"LANE_UNLOAD LANE={lane.name}, then check that the tube is "
                                f"empty.")
        elif (sure
              and left is not None):
            self._bmcu_moved(slot, left)
            self._bmcu_unsure.discard(slot)

    def feed_to(self, lane: Any, seen: Callable[[], bool], gcmd: AFCGcmd,
                timeout: Optional[float] = None) -> bool:
        """
        Feed a lane out of its bay until a check sees its filament, then reel it back to the bay,
        or a BMCU's to where it began.

        :param lane: a lane with filament in its bay
        :param seen: called while the lane feeds, True once its filament was seen
        :param gcmd: command context the lane select and the reel-back run through
        :param timeout: seconds to feed for at the most, None for the time the bowden length
        takes plus `load_retry_timeout`
        :return bool: True when the check saw the filament
        """
        if self._bridge is None:
            self.logger.warning(f"{self.name}: BridgeBox not connected, cannot feed "
                                f"{lane.name}")
            return False
        self._wait_scan(self._slot_of(lane))
        bmcu = self._is_bmcu()
        if bmcu:
            self._ready_bmcu(lane, gcmd)
        ok, slot = self.select_lane(lane, gcmd=gcmd)
        if not ok:
            self.logger.warning(f"{self.name}: lane {lane.name} is not mapped to an AMS slot")
            return False
        if timeout is None:
            timeout = min(self.afc_bowden_length / DEADLINE_MMPS + self.load_retry_timeout,
                          LOAD_SENSOR_MAX_S)
        reactor = self.afc.reactor
        found = False
        sure = slot not in self._bmcu_unsure
        if bmcu:
            # Until it is back.
            self._bmcu_unsure.add(slot)
            self._hold_odom_start(lane)
            # Or the next load measures its path from here to where an older load arrived.
            self._load_odom_at_sensor = None
        self._load_in_progress = True
        self._load_odom_lo = self._load_odom_hi = None
        try:
            # As a load does: a busy unit skips its preload, and a BMCU has none.
            if not (self._is_ht()
                    or self._is_lite()
                    or bmcu
                    or self._heating_now()):
                self._bridge.send({"cmd": "prime", "unit": self.ams_index, "slot": slot})
            deadline = reactor.monotonic() + timeout
            kicked: Optional[float] = None
            while reactor.monotonic() < deadline:
                now = reactor.monotonic()
                if self._feed_must_end(lane):
                    break
                # A feed is one frame the bridge repeats, so it is asked for again as a load does.
                if (kicked is None
                    or now - kicked >= self.load_retry_interval):
                    self.feed(lane, self.load_retry_pulse)
                    kicked = now
                reactor.pause(now + 0.1)
                self._take_odom_start(lane)
                if seen():
                    found = True
                    break
                fed_out = self._fed_out_mm()
                if fed_out is not None:
                    self.logger.warning(f"{self.name}: {lane.name} was fed {fed_out:.0f}mm and "
                                        f"nothing saw it, so its feed was stopped. Check that "
                                        f"its tube is connected and clear.")
                    break
        finally:
            try:
                # Also when the feed was cut short, or the bridge goes on repeating it.
                self._stop_feed(lane)
            finally:
                self._load_in_progress = False
        if bmcu:
            self._bmcu_feed_back(lane, slot, sure, gcmd)
            return found
        self._reel_back_fed(lane, gcmd)
        return found

    def _bmcu_misplaced(self, lane: Any, gcmd: AFCGcmd) -> bool:
        """
        Whether it is not known where along its tube a BMCU's lane begins a feed, so that the feed
        does not measure the tube. A BMCU that can takes the lane home first.

        :param lane: the lane to measure with
        :param gcmd: command context the lane select runs through
        :return bool: True when it is not known, False also for a lane that cannot be fed
        """
        slot = self._slot_of(lane)
        if (slot is None
            or self._bridge is None):
            return False
        homes = pulls_home(self.fw_version, self.fw_model)
        self._load_in_progress = True
        try:
            self._stage_again(lane, gcmd)
            if (homes
                and (slot in self._bmcu_parked
                     or slot in self._bmcu_unsure)):
                self.select_lane(lane, gcmd=gcmd)
                self._pull_home(lane)
        finally:
            self._load_in_progress = False
        return (slot in self._bmcu_parked
                or slot in self._bmcu_unsure
                or (homes
                    and slot not in self._bmcu_stage))

    def measure_to(self, lane: Any, seen: Callable[[], bool], gcmd: AFCGcmd) -> Optional[float]:
        """
        Feed a lane out of its bay until a check sees its filament, or until its buffer finds
        it at the extruder gears where the buffer stands in for the toolhead sensor, reel it
        back to the bay, and say how far the unit's odometer counted it going.

        :param lane: a lane with filament in its bay
        :param seen: called while the lane feeds, True once its filament was seen
        :param gcmd: command context the lane select and the reel-back run through
        :return Optional[float]: mm from the bay to where the lane was seen, None when it was
        not seen or the odometer gave no path
        """
        if self._is_lite():
            self.logger.warning(f"{self.name}: an AMS Lite cannot reel {lane.name} back to its "
                                f"spool, so it measures no path by feeding")
            return None
        ramming = afcBambuAMS._buffer_is_toolhead_sensor(lane)
        bmcu = self._is_bmcu()
        if (bmcu
            and ramming):
            self.logger.warning(f"{self.name}: the buffer of a BMCU cannot tell when {lane.name} "
                                f"is at the extruder gears, so it measures no path. Set the "
                                f"tube length by hand.")
            return None
        if (bmcu
            and self._bmcu_misplaced(lane, gcmd)):
            self.logger.warning(f"{self.name}: it is not known how far along its tube "
                                f"{lane.name} begins, so it measures no path. Take its filament "
                                f"out of the BMCU, put it in again, then measure again.")
            return None
        if (ramming
            and not self._gate_clear(lane)):
            self.logger.warning(f"{self.name}: the buffer of {lane.name} reads filament at the "
                                f"extruder gears before the lane was fed, so it measures no "
                                f"path. Check that the toolhead is unloaded.")
            return None
        at: List[Optional[float]] = []
        out = self._staged_out(self._slot_of(lane))

        def arrived() -> bool:
            """
            Note the odometer where the lane was seen, or where its buffer found it.

            :return bool: True once the lane is there
            """
            if not (seen()
                    or (ramming
                        and self._toolhead_sensor_triggered(lane))):
                return False
            pos = self._feed_odom_mm(lane)
            if (bmcu
                and pos is not None):
                # Its odometer counts from power on, and the lane can begin past its home.
                fed = self._load_fed_mm(lane)
                pos = None if (fed is None
                               or pos >= BMCU_ODOM_TRUST_MM) else fed + out
            at.append(pos)
            return True

        found = self.feed_to(lane, arrived, gcmd)
        if ramming:
            # As an unload does: the load its buffer latched would end the next feed at once.
            lane.disable_buffer()
        if not found:
            return None
        mm = at[0]
        if (mm is None
            or mm < self.ODOM_PATH_MIN_MM
            or mm > self.ODOM_PATH_MAX_MM):
            self.logger.warning(f"{self.name}: the odometer gave no path for {lane.name}, it "
                                f"read {mm} where the lane was seen")
            return None
        self.logger.info(f"{self.name}: {lane.name} went {mm:.0f} mm by the unit's odometer")
        return mm

    def _gate_clear(self, lane: Any) -> bool:
        """
        Reset the buffer that stands in for a lane's toolhead sensor, as an unload does, and
        wait for it to read no filament at the extruder gears, for `GATE_CLEAR_MAX_S` at the
        most.

        :param lane: a lane on an extruder with `pin_tool_start: buffer`
        :return bool: True once the buffer reads none
        """
        lane.disable_buffer()
        reactor = self.afc.reactor
        began = reactor.monotonic()
        now = began
        while self._toolhead_sensor_triggered(lane):
            if now - began >= GATE_CLEAR_MAX_S:
                return False
            reactor.pause(now + 0.1)
            now = reactor.monotonic()
        return True

    def _tag_read(self, slot: int) -> bool:
        """
        Whether the unit read the tag of a bay since its scan was opened.

        :param slot: 0-based AMS slot index on this unit
        :return bool: True once it did
        """
        info = self._slots[slot] or {}
        seq = info.get("scan_seq")
        return (seq is not None
                and seq != self._scan_seq0.get(slot)
                and info.get("scan_res") == 1)

    def _tag_answered(self, slot: int) -> bool:
        """
        Whether the unit has answered the tag scan open on a bay, with a read or with no tag. The
        measurement that may follow is not waited for.

        :param slot: 0-based AMS slot index on this unit
        :return bool: True once the tag answer is in
        """
        return self._scan_notag[slot] or self._tag_read(slot)

    def _wait_scan(self, slot: Optional[int]) -> float:
        """
        Wait while the unit reads the tag of the spool in a bay, for `SCAN_VERDICT_CAP` at the
        most: a unit does not feed a spool it is reading.

        :param slot: 0-based AMS slot index on this unit, None for a lane that has none
        :return float: seconds waited
        """
        reactor = self.afc.reactor
        began = reactor.monotonic()
        now = began
        while (slot is not None
               and self._scan_t0[slot] is not None
               and not self._tag_answered(slot)
               and now - began < self.SCAN_VERDICT_CAP):
            reactor.pause(now + 0.5)
            now = reactor.monotonic()
        if now > began:
            self.logger.debug(f"{self.name}: waited {now - began:.1f}s for the scan of the "
                              f"spool in slot {slot} before feeding it")
        return now - began

    def _report_seqs(self) -> Tuple[Optional[tuple], int]:
        """
        The counters the unit's reports of a move count on.

        :return tuple: (the `_settle_seqs` counters, the tray releases)
        """
        return self._settle_seqs(), self._tray_release_seq()

    def _wait_feed_stopped(self) -> float:
        """
        Wait until the unit's reports of a feed that was just stopped have come in and gone
        quiet. One that comes in after the next move was sent ends that move's wait, and the
        stop that follows a wait cuts the move short.

        :return float: seconds waited
        """
        reactor = self.afc.reactor
        began = reactor.monotonic()
        now = began
        last = self._report_seqs()
        heard: Optional[float] = None
        while now - began < FEED_STOP_MAX_S:
            reactor.pause(now + 0.05)
            now = reactor.monotonic()
            seqs = self._report_seqs()
            if seqs != last:
                last = seqs
                heard = now
            elif (heard is not None
                  and now - heard >= FEED_STOP_QUIET_S):
                break
        said = "" if heard is not None else ", and it reported nothing"
        self.logger.debug(f"{self.name}: waited {now - began:.1f}s for the stopped feed to "
                          f"settle{said}")
        return now - began


def load_config_prefix(config: Any) -> afcBambuAMS:
    """
    Klipper entry point for a prefixed [AFC_BambuAMS <name>] section.

    :param config: The Klipper config object for the unit section
    :return afcBambuAMS: the configured unit
    """
    return afcBambuAMS(config)
