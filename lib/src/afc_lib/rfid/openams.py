# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# OpenAMS RFID. The mainboard's RFID A (SPI1) and RFID B (SPI2) are FM17580 readers,
# register-compatible with the MFRC522, so each reader section gets its own `spi_bus:`
# and `cs_pin`. The stock OpenAMS firmware is built without SPI, so a reader section
# fails at config time until the firmware is rebuilt with SPI on the RFID pins.
#
#   [AFC_OpenAMS AMS_1]
#   rfid: True                              # other knobs as rfid_<option>
#   rfid_reader0_spi_bus: spi1              # each reader: spi_bus, cs_pin, reset_pin and
#   rfid_reader0_cs_pin: ...                # the slots it serves
#   rfid_reader0_slots: 0, 1
from __future__ import annotations
import traceback
from configparser import Error as error
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

try: from afc_lib.utils import ERROR_STR
except:
    error_str = f"Error when trying to import afc_lib.utils.ERROR_STR\n{traceback.format_exc()}"
    raise error(error_str)

from afc_lib.rfid.readers import read_tag, Mfrc522, MifareClassic
from afc_lib.rfid.write import StageError, register_reader
from afc_lib.rfid.config import (PrefixedConfig, decode_key, lane_slots, reader_indexes,
                                 slot_list, unit_reader_config)
from afc_lib.rfid.hub import hub_for
try: from afc_lib.rfid.core import AFCUnitRFID
except:
    error_str = ERROR_STR.format(import_lib="AFC_RFID", trace=traceback.format_exc())
    raise error(error_str)

if TYPE_CHECKING:
    from afc_lib.utils import AFCGcmd
    from configfile import ConfigWrapper
    from gcode import GCodeCommand
    from extras.AFC_lane import AFCLane

# MFRC522 SPI mode 0: the address byte is (reg<<1) and a read sets the MSB (0x80).
# 5 MHz is a safe default; the FM17580 SPI tops out at 10.
_MFRC522_SPI_MODE = 0
_MFRC522_SPI_SPEED = 5000000


class _OamsSpiRegLink:
    """
    Adapt a Klipper ``MCU_SPI`` to the reg_read/reg_write reader contract the
    shared Mfrc522/MifareClassic/read_tag stack expects.

    MFRC522 SPI framing: write = ``[(reg<<1), val]``; read = ``[0x80|(reg<<1),
    0x00]`` with the value in the second returned byte.

    :param spi: Klipper ``MCU_SPI`` for this reader.
    """

    def __init__(self, spi: Any) -> None:
        """
        Register link over a Klipper SPI object.

        :param spi: the MCU SPI object
        """
        self.spi = spi

    def reg_read(self, reg: int) -> int:
        """
        Read one MFRC522 register over SPI (address byte 0x80|(reg<<1)).

        :param reg: MFRC522 register address.
        :return int: The register value.
        """
        addr = 0x80 | ((reg << 1) & 0x7E)
        params = self.spi.spi_transfer([addr, 0x00])
        resp = bytearray(params['response'])
        return resp[1] if len(resp) > 1 else 0

    def reg_write(self, reg: int, val: int) -> None:
        """
        Write one MFRC522 register over SPI (address byte (reg<<1)).

        :param reg: MFRC522 register address.
        :param val: Byte value to write.
        """
        self.spi.spi_send([(reg << 1) & 0x7E, val & 0xFF])


class AFC_OpenAMS_rfid_reader:
    """
    One FM17580 reader on the OpenAMS (RFID A or RFID B), wrapping a Klipper
    ``MCU_SPI``.

    Configured as the unit's ``rfid_reader<n>_`` options: ``cs_pin`` (+ ``spi_bus`` or
    software-SPI pins), an optional ``reset_pin``, and the ``slots`` it serves.
    Both readers share one SPI bus and differ only by their CS pin.

    :param config: one reader's ``rfid_reader<n>_`` options, read as one section.
    """

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Set up one OpenAMS RFID reader section.

        :param config: one reader's ``rfid_reader<n>_`` options
        """
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.logger = self.printer.load_object(config, "AFC").logger
        # `bus` is imported here so the module still loads without it in unit tests.
        try:
            from extras import bus
        except (ImportError, ValueError):
            import bus
        self.spi = bus.MCU_SPI_from_config(config, _MFRC522_SPI_MODE, pin_option="cs_pin",
                                           default_speed=_MFRC522_SPI_SPEED, cs_active_high=False)
        self.link = _OamsSpiRegLink(self.spi)
        # Optional hardware reset / power-down line (MFRC522 NRSTPD). Held HIGH
        # to keep the chip enabled; the Mfrc522 class does a soft reset on read.
        self._reset_pin = None
        reset_pin = config.get("reset_pin", None)
        if reset_pin:
            ppins = self.printer.lookup_object("pins")
            self._reset_pin = ppins.setup_pin("digital_out", reset_pin)
            self._reset_pin.setup_start_value(1, 1)
        self.slots = slot_list(config)


class AFC_OpenAMS_rfid(AFCUnitRFID):
    """
    Coordinator for the OpenAMS RFID readers. Turned on with ``rfid: True``
    in the OpenAMS unit section.

    Ties the unit's ``rfid_reader<n>_`` readers to lanes via a
    ``lane_slot_map`` and drives a read: pick the lane's slot, read that slot's
    reader, decode and apply to the lane through the shared AFC_RFID path.

    :param config: the OpenAMS unit's ``rfid_`` options, read as one
        section.
    """

    def __init__(self, config: ConfigWrapper, unit: Any,
                 readers: List[AFC_OpenAMS_rfid_reader], commands: Any) -> None:
        """
        Set up the OpenAMS RFID coordinator: readers, keys and commands.

        :param config: the OpenAMS unit's ``rfid_`` options
        :param unit: the OpenAMS this coordinator reads for
        :param readers: the unit's readers
        :param commands: the type's RfidHub, which registers the g-code commands
        """
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        # self.afc stays None until klippy:connect; guards use it as the ready marker.
        self.logger = self.printer.load_object(config, "AFC").logger
        self.afc = None
        self.log_prefix = "OpenAMS RFID"
        self.auto_create = config.getboolean("auto_spoolman_create", False)

        self.unit = unit
        self.readers = readers

        self.bambu_master_key = decode_key(config, "bambu_master_key")
        self.creality_key = decode_key(config, "creality_key")
        self.creality_encryption_key = decode_key(config, "creality_encryption_key")
        # Warn loudly: a missing key makes every Bambu tag uid-only, which looks
        # like an antenna/positioning problem.
        if self.bambu_master_key is None:
            self.logger.warning("AFC_OpenAMS_rfid: no bambu_master_key resolved (section "
                                "option or [AFC_RFID]). Bambu tags will not decode")

        # lane -> physical slot (e.g. "lane4:0, lane5:1, ...").
        self._lane_slot = lane_slots(config)

        self._slot_reader: Dict[int, AFC_OpenAMS_rfid_reader] = {}
        self._no_reader_warned: set[int] = set()

        commands.register_command("OAMS_RFID_READ", self.cmd_OAMS_RFID_READ,
                                  desc=self.cmd_OAMS_RFID_READ_help)
        self.printer.register_event_handler("klippy:connect", self._on_connect)

    def _on_connect(self) -> None:
        """
        Resolve the AFC object and index each reader by the slots it serves.

        Indexing by physical slot lets a lane's slot map straight to its reader.
        """
        self.afc = self.printer.lookup_object("AFC", None)
        for reader in self.readers:
            for slot in reader.slots:
                if slot in self._slot_reader:
                    self.logger.warning(f"AFC_OpenAMS_rfid: slot {slot} served by "
                                        f"more than one reader "
                                        f"({self._slot_reader[slot].name} and {reader.name})")
                self._slot_reader[slot] = reader
        # Offer every reader to the shared tag writer (AFC_RFID_WRITE).
        for rdr in dict.fromkeys(self._slot_reader.values()):
            register_reader(
                self.printer, f"oams:{rdr.name}",
                f"OpenAMS {rdr.name} (slots "
                f"{', '.join(str(s) for s in rdr.slots)})",
                self, lambda r=rdr: r.link,
                stage_around=lambda ln, body, gcmd, r=rdr: self._stage_write_around(
                    ln, r, body, gcmd=gcmd),
                serves=lambda ln, r=rdr: self._lane_slot.get(ln) in r.slots)
        if not self._slot_reader:
            self.logger.warning("AFC_OpenAMS_rfid: no rfid_reader<n>_ options in the unit section, "
                                "RFID reads will no-op")

    def _stage_write_around(self, lane_name: str, rdr: Any, body: Callable[..., Any], *,
                            gcmd: AFCGcmd) -> None:
        """
        AFC_RFID_WRITE / AFC_RFID_ENROLL LANE= on an OpenAMS lane: run the
        unit's scan feed (AFC_OAMS_RFID_SCAN), write the tag where the scan
        stops on it, then unwind back to the bay. Runs on the reactor.

        :param lane_name: the lane whose spool carries the tag
        :param rdr: the reader the write was sent to
        :param body: the write, called with the sister-tag excluder
        :param gcmd: command context the scan is run through
        :raises StageError: when the spool must not or cannot be turned
        """
        lanes = getattr(self.afc, "lanes", None) or {}
        lane = lanes.get(lane_name)
        unit = getattr(lane, "unit_obj", None) if lane is not None else None
        if (lane is None
            or not hasattr(unit, "_do_rfid_scan")):
            error_str = f"{lane_name} is not an OpenAMS lane"
            raise StageError(error_str)
        rfid_slot = unit._rfid_scan_slot(self, lane)
        if rfid_slot not in getattr(rdr, "slots", ()):
            owner = self._slot_reader.get(rfid_slot)
            hint = (f"; write it with READER=oams:{owner.name}"
                    if owner is not None else "")
            error_str = f"{lane_name} is not on {rdr.name}{hint}"
            raise StageError(error_str)
        if unit._operation_active:
            error_str = "the OpenAMS is busy; try again once the current operation completes"
            raise StageError(error_str)
        reason = unit._rfid_scan_blocked_reason(lane)
        if reason is not None:
            error_str = f"the scan feed is blocked: {reason}"
            raise StageError(error_str)
        slot = unit._spool_map.get(lane_name)
        if (slot is None
            or unit.oams is None
            or not unit.oams.is_bay_ready(slot)):
            error_str = (f"no filament inserted in {lane_name} (the write "
                         f"feeds the lane to turn the spool)")
            raise StageError(error_str)
        held: List[bool] = []

        def _hold(excluded: Callable[[str], bool]) -> None:
            """
            Run the write with the tag stopped at the reader.

            :param excluded: sister-tag excluder passed through to the write
            """
            held.append(True)
            body(excluded)

        unit._rfid_scanned.discard(lane_name)
        unit._do_rfid_scan(lane, hold=_hold, gcmd=gcmd)
        if not held:
            error_str = (f"no tag on {lane_name} came to rest at the "
                         f"reader; the lane is back in its bay")
            raise StageError(error_str)

    def _get_slot(self, lane_name: str) -> Optional[int]:
        """
        Return the physical slot a lane maps to, or None if unmapped.

        :param lane_name: AFC lane name.
        :return int: The mapped physical slot, or None if unmapped.
        """
        return self._lane_slot.get(lane_name)

    def scan_command(self, lane: Any) -> Optional[Tuple[str, bool]]:
        """
        AFC_RFID_SCAN's read of a lane: AFC_OAMS_RFID_SCAN feeds the spool past the reader and
        unwinds it, so not on the lane in the toolhead.

        :param lane: an AFC lane of the unit
        :return Optional[tuple]: the command and whether it can run now, None without a slot
        """
        if self._get_slot(lane.name) is None:
            return None
        return (f"AFC_OAMS_RFID_SCAN UNIT={lane.unit_obj.name} LANE={lane.name}",
                not getattr(lane, "tool_loaded", False))

    def read_slot(self, slot: int) -> Optional[dict]:
        """
        Read the tag on a physical slot via its reader; return the raw tag
        dict (uid + decoded filament), or None.

        The tag is only reliably in range while the spool is spinning during a
        feed, so callers read repeatedly across a feed (stage-read integration).

        :param slot: Physical OpenAMS slot index.
        :return dict: Raw read_tag() result, or None if no reader / no tag.
        """
        reader = self._slot_reader.get(slot)
        if reader is None:
            if slot not in self._no_reader_warned:
                self._no_reader_warned.add(slot)
                self.logger.warning(f"AFC_OpenAMS_rfid: no reader configured for slot {slot}")
            return None
        return read_tag(reader.link, bambu_master_key=self.bambu_master_key,
                        creality_key=self.creality_key,
                        creality_encryption_key=self.creality_encryption_key)

    def scan_slot_uids(self, slot: int) -> List[str]:
        """
        Enumerate every tag UID currently in a slot's reader field.

        Used before a scan feed to take the sister-tag baseline: on the shared
        antenna a seated neighbor spool's tag may already be in range, and
        only a new uid appearing during the feed belongs to the moving spool.
        Each found tag is HALTed so the next request reaches the one behind it.

        :param slot: Physical OpenAMS slot index.
        :return list: uid hex strings for every tag seen (empty field = []).
        """
        reader = self._slot_reader.get(slot)
        if reader is None:
            return []
        seen: List[Any] = []
        try:
            MifareClassic(Mfrc522(reader.link)).activate(is_excluded=lambda h: True, seen=seen)
        except Exception as e:
            self.logger.debug(f"scan_slot_uids failed on slot {slot}: {e}",
                              traceback=traceback.format_exc())
        return [u for (u, _sak, _ex) in seen]

    def read_slot_excluding(self, slot: int, exclude: Any) -> Optional[dict]:
        """
        Full tag read on a slot with sister uids excluded (HALTed), so the
        stationary read after a scan-feed detection can't decode the
        neighbor's seated tag by mistake.

        :param slot: Physical OpenAMS slot index.
        :param exclude: container of uid hex strings to ignore (sisters).
        :return dict: Raw read_tag() result, or None.
        """
        reader = self._slot_reader.get(slot)
        if reader is None:
            return None
        return read_tag(reader.link, bambu_master_key=self.bambu_master_key,
                        creality_key=self.creality_key,
                        creality_encryption_key=self.creality_encryption_key,
                        is_excluded=lambda h: h in exclude)

    def read_lane(self, lane_name: str, gcmd: AFCGcmd) -> Optional[dict]:
        """
        Read a lane's tag (by its mapped slot) and apply it. Returns slot_info
        or None.

        :param lane_name: AFC lane name.
        :param gcmd: Command context the spool assignment is run through.
        :return dict: The applied slot_info, or None if unmapped / no tag.
        """
        slot = self._get_slot(lane_name)
        if slot is None:
            self.logger.warning(f"AFC_OpenAMS_rfid: lane {lane_name!r} has no slot "
                                f"(set lane_slot_map)")
            return None
        tag = self.read_slot(slot)
        if (not tag
            or not tag.get("filament")):
            # A tag may still have been seen (e.g. missing decode key): record
            # its UID/type so get_status shows what was detected.
            if tag:
                self.record_tag_read(lane_name, None, decoded=False, uid=tag.get("uid", "") or "",
                                     tag_type=tag.get("tag_type", "") or "")
            return None
        lane = None
        if (self.afc is not None
            and hasattr(self.afc, "lanes")):
            lane = self.afc.lanes.get(lane_name)
        if lane is None:
            slot_info = self._map(tag)
            self.record_tag_read(lane_name, slot_info)
            return slot_info
        return self.apply_to_lane(lane, tag, gcmd=gcmd)

    def apply_to_lane(self, lane: AFCLane, tag: dict, gcmd: AFCGcmd, keep: bool = False) -> dict:
        """
        Put a read tag on its lane. The scan after an insert, the only read not run by a command,
        leaves the lane the spool that was set for that insert.

        :param lane: AFC lane the tag was read for
        :param tag: Raw read_tag() result
        :param gcmd: Command context the read runs through.
        :param keep: the lane keeps the spool it has, and the tag only fills in what that lacks
        :return dict: The decoded slot_info
        """
        if gcmd == "callback":
            keep = self._next_spool_stays(lane, lane._afc_staged_spool_id)
        return super().apply_to_lane(lane, tag, gcmd=gcmd, keep=keep)

    def get_status(self, eventtime: Optional[float] = None) -> dict:
        """
        Report the configured reader slots and the lane->slot map.

        :param eventtime: Reactor event time (unused; kept for the status API).
        :return dict: The reader slots and lane_slot_map.
        """
        return {
            "slots": sorted(self._slot_reader.keys()),
            "lane_slot_map": dict(self._lane_slot),
            "last_reads": self.last_reads_status(),
        }

    cmd_OAMS_RFID_READ_help = "Read an OpenAMS RFID tag: OAMS_RFID_READ LANE=<name> | SLOT=<n>"
    def cmd_OAMS_RFID_READ(self, gcmd: GCodeCommand) -> None:
        """
        Read an OpenAMS RFID tag and apply it to the lane.

        With SLOT= the raw slot is read and reported without applying it.

        Usage
        -------
        `OAMS_RFID_READ LANE=<name> | SLOT=<n>`

        Example
        -------
        ```
        OAMS_RFID_READ LANE=lane4
        ```
        """
        lane_name = gcmd.get("LANE", None)
        slot = gcmd.get_int("SLOT", None)
        if (lane_name is None
            and slot is None):
            error_str = "OAMS_RFID_READ requires LANE= or SLOT="
            raise gcmd.error(error_str)
        if lane_name is not None:
            si = self.read_lane(lane_name, gcmd=gcmd)
            if si is None:
                hint = self.undecoded_hint(lane_name)
                gcmd.respond_info(f"OpenAMS RFID: no tag decoded on {lane_name}{hint}")
            else:
                gcmd.respond_info(
                    f"OpenAMS RFID: {lane_name} -> {si.get('brand', '')} "
                    f"{si.get('material', '')}")
            return
        tag = self.read_slot(slot)
        mapped = self._map(tag) if tag else None
        gcmd.respond_info(f"OpenAMS RFID: slot {slot} -> {mapped}")



def attach(unit: Any, config: ConfigWrapper) -> AFC_OpenAMS_rfid:
    """
    Turn RFID on for a OpenAMS whose section says ``rfid: True``: its ``rfid_`` options build
    the unit's own coordinator, and each ``rfid_reader<n>_`` group one of its readers. Every
    OpenAMS's coordinator joins the ``AFC_OpenAMS_rfid`` hub, which carries the commands and
    the status.

    :param unit: the OpenAMS being configured
    :param config: the unit's section
    :return AFC_OpenAMS_rfid: the unit's coordinator
    """
    hub = hub_for(config.get_printer(), "AFC_OpenAMS_rfid", "OpenAMS")
    readers = [
        AFC_OpenAMS_rfid_reader(PrefixedConfig(config, f"rfid_reader{idx}_",
                                               f"AFC_OpenAMS_rfid {unit.name}_reader{idx}"))
        for idx in reader_indexes(config)]
    coordinator = AFC_OpenAMS_rfid(unit_reader_config(config, "AFC_OpenAMS_rfid"), unit, readers,
                                   hub)
    hub.add(coordinator, unit)
    return coordinator
