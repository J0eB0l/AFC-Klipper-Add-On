# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# ACE 2 Pro RFID. _Ace2RegLink reaches the unit's MFRC522 readers through the firmware
# passthrough (register read/write and reader power) on the unit's own serial link;
# AFC_ACE2_RFID reads a slot's tag and applies it to the lane. The MIFARE, crypto and
# brand logic stays host side in AFC_rfid_readers.
from __future__ import annotations
import contextlib
import math
import traceback
from configparser import Error as error
from typing import (TYPE_CHECKING, Any, Callable, Dict, Iterator, List, Optional, Sequence, Tuple)

if TYPE_CHECKING:
    from extras.AFC_utils import AFCGcmd
    from configfile import ConfigWrapper
    from gcode import GCodeCommand
    from extras.AFC import afc
    from extras.AFC_lane import AFCLane

try: from extras.AFC_utils import ERROR_STR
except:
    error_str = f"Error when trying to import AFC_utils.ERROR_STR\n{traceback.format_exc()}"
    raise error(error_str)

from extras.AFC_rfid_readers import MAX_FIELD_TAGS, read_tag, Mfrc522, MifareClassic
from extras.AFC_rfid_scan import register as register_rfid_scan
from extras.AFC_rfid_write import StageError, register_reader
from extras.AFC_rfid_keys import decode_key, lane_slots
try: from extras.AFC_RFID import (sync_rfid_to_spoolman, apply_filament_defaults,
                                  build_filament_name, prompt_hold_spool,
                                  dismiss_prompt, AFCUnitRFID, log_fault,
                                  resolve_rfid_keys)
except:
    error_str = ERROR_STR.format(import_lib="AFC_RFID", trace=traceback.format_exc())
    raise error(error_str)


class _Ace2RegLink:
    """Adapts an ACE2 serial object to the reg_read/reg_write reader contract.

    Each read/write is one passthrough command over the existing ACE2 link:
      reg-read     -> send_command('mfrc522_reg_read',     {'arg': (slot<<16)|reg})
      reg-write    -> send_command('mfrc522_reg_write',    {'arg': (slot<<16)|(reg<<8)|val})
      reader-power -> send_command('mfrc522_reader_power', {'arg': (slot<<16)|on})
    """
    def __init__(self, ace2: Any, slot: int, power_index: Optional[int] = None,
                 reg_timeout: float = 2.0) -> None:
        """
        Register link that routes MFRC522 access through the ACE2 serial link.

        :param ace2: the afcACE2 printer object
        :param slot: reader chip-select index
        :param power_index: slot index for the power command, defaults to slot
        :param reg_timeout: seconds to wait for a register reply
        """
        self._ace2 = ace2
        # Each slot has its own MFRC522 on the shared SPI2 bus, selected by this index.
        self.slot = slot & 0xFF
        # Power is per reader pair (PD12/PD13 cover slots 0-1 / 2-3).
        self.power_index = (self.slot if power_index is None
                            else power_index & 0xFF)
        # A cold reader can stall a reg op, so each one is bounded.
        self._reg_timeout = reg_timeout

    def _conn(self) -> Any:
        """
        Fetch the live ACE2 serial connection at call time.

        The connection (afcACE._ace) may be recreated, so it is never cached.

        :return Any: the serial connection object
        """
        conn = getattr(self._ace2, "_ace", None)
        if conn is None:
            error_str = "ACE2 serial not connected"
            raise IOError(error_str)
        return conn

    def reg_read(self, reg: int) -> int:
        """
        Read one MFRC522 register through send_command.

        :param reg: register address
        :return int: register value
        """
        arg = (self.slot << 16) | (reg & 0xFF)
        res = self._send("mfrc522_reg_read", arg)
        return int((res or {}).get("val", 0)) & 0xFF

    def reg_write(self, reg: int, val: int) -> None:
        """
        Write one MFRC522 register through send_command.

        :param reg: register address
        :param val: value to write
        """
        arg = (self.slot << 16) | ((reg & 0xFF) << 8) | (val & 0xFF)
        self._send("mfrc522_reg_write", arg)

    def _send(self, method: str, arg: int) -> Any:
        """
        Send one register command.

        :param method: mfrc522_reg_read or mfrc522_reg_write
        :param arg: the packed argument
        :return Any: the command's result
        """
        return self._conn().send_command(method, {"arg": arg}, timeout=self._reg_timeout)

    def reader_power(self, on: bool) -> None:
        """
        Switch the reader power (firmware cmd 0x52).

        Indexed by the per-pair power_index, which may differ from the per-slot
        reg index.

        :param on: True to power the reader
        """
        arg = (self.power_index << 16) | (1 if on else 0)
        self._conn().send_command("mfrc522_reader_power", {"arg": arg}, timeout=self._reg_timeout)

    def set_rfid_enable(self, phys_slot: int, enable: bool) -> None:
        """
        Enable or disable the firmware identify loop for a physical slot.

        Firmware cmd 0x0E; the firmware maps slot>>1 to the shared reader.
        Disabling frees the reader and gates its power off so the host can drive
        it. Sent fire-and-forget so a missing ack can't stall the read; wire
        order still puts it ahead of the following synchronous commands.

        :param phys_slot: physical slot index
        :param enable: True to hand the reader back to the firmware
        """
        conn = self._conn()
        conn.send_command_async("set_rfid_enable",
                                {"index": phys_slot & 0xFF, "enable": bool(enable)})


class _SpoolTurn:
    """Moves a staged lane to turn its spool past the reader. The unit's encoder
    says how far the lane stands from where it was."""
    #: A move can end this many mm short, so that close to a place is there.
    NEAR_MM = 3.0

    def __init__(self, ace2: Any, slot: int,
                 room: Tuple[float, float] = (-math.inf, math.inf)) -> None:
        """
        Start where the lane stands.

        :param ace2: the afcACE2 printer object
        :param slot: physical slot
        :param room: how far back and on the search for a tag may take the lane, mm
            past where it stands now
        """
        self._ace2 = ace2
        self._slot = slot
        self.room = room
        #: mm past where the lane was, None once the unit could not say
        self.pos: Optional[float] = 0.0

    def move(self, mm: float, speed: float, stop: Callable[[], bool] = lambda: False) -> None:
        """
        Feed the lane on or wind it back.

        :param mm: how far; negative winds back
        :param speed: mm/s
        :param stop: called while the lane moves, True to stop it there
        :raises StageError: when the lane did not move as asked
        """
        moved, reason = self._ace2._run_until(self._slot, mm, speed, stop)
        self.pos = None if moved is None else self.pos + moved
        if reason:
            error_str = (f"the {abs(mm):.0f}mm {'feed' if mm > 0 else 'wind back'} on slot "
                         f"{self._slot} failed: {reason}")
            raise StageError(error_str)

    def go_to(self, target: float, speed: Optional[float] = None) -> None:
        """
        Move the lane to a place. A move can end a little short, so a second
        one covers the rest.

        :param target: mm past where the lane was
        :param speed: mm/s; None for the unit's feed or retract speed
        :raises StageError: when a move did not run as asked
        """
        for _ in range(2):
            mm = target - self.pos
            if abs(mm) <= self.NEAR_MM:
                return
            self.move(mm, speed or (self._ace2.feed_speed if mm > 0
                                    else self._ace2.retract_speed))

    def where(self) -> str:
        """
        Where the lane was left, for the message of a failed scan.

        :return str: the end of a sentence
        """
        if self.pos is None:
            return "how far the lane stands from where it was is unknown, check it before loading"
        if abs(self.pos) <= self.NEAR_MM:
            return "the lane is back where it was"
        return (f"the lane stands {abs(self.pos):.0f}mm "
                f"{'past' if self.pos > 0 else 'short of'} where it was, check it before loading")


class AFC_ACE2_RFID(AFCUnitRFID):
    """Reads ACE 2 Pro spool tags via the firmware passthrough and applies them
    to AFC lanes. Configure with ``[AFC_ACE2_rfid]``."""

    def __init__(self, config: "ConfigWrapper") -> None:
        """
        Set up the ACE2 RFID section: keys, options, lane map and commands.

        :param config: the [AFC_ACE2_rfid] section
        """
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        # self.afc stays None until klippy:ready; the guards use it as the ready marker.
        self.logger = self.printer.load_object(config, 'AFC').logger
        self._scan_running = False
        self.gcode = self.printer.lookup_object("gcode")

        self.bambu_master_key = decode_key(config, "bambu_master_key")
        # Creality CFS keys, both needed: key is the u_key, encryption_key the d_key.
        self.creality_key = decode_key(config, "creality_key")
        self.creality_encryption_key = decode_key(config, "creality_encryption_key")
        self.auto_create = config.getboolean("auto_spoolman_create", False)
        self.log_prefix = "ACE2 RFID"
        # The insert feed spins the spool past the reader; retries catch the tag as it settles.
        self.read_on_insert = config.getboolean("read_on_insert", True)
        self.read_on_insert_attempts = config.getint("read_on_insert_attempts", 3, minval=1)
        self.read_on_insert_delay = config.getfloat("read_on_insert_delay", 1.0, minval=0.0)
        self.read_reg_timeout = config.getfloat("read_reg_timeout", 0.8, minval=0.2)
        # Two readers, one per slot pair, so reg r/w uses slot>>1 unless per-slot is opted in.
        self.reader_reg_per_slot = config.getboolean("reader_reg_per_slot", False)
        # Inserts still stage to the hub as a plain feed; ACE_RFID_READ still works.
        self.disable_rfid = config.getboolean("disable_rfid", False)
        # Feed assist is suppressed for the read, or its stuck-spool check would trip while
        # the feed pauses.
        self.stage_read = config.getboolean("stage_read", True)
        # Slower coasts less past the antenna after the stop.
        self.stage_scan_speed = min(90.0, config.getfloat("stage_scan_speed", 25.0, minval=1.0))
        self.stage_read_hold_attempts = config.getint("stage_read_hold_attempts", 3, minval=1)
        # It must exceed one spool revolution so the tag sweeps past.
        self.stage_scan_dist = config.getfloat("stage_scan_dist", 600.0, minval=0.0)
        # Two slots share one reader, so a UID matching the loaded sibling's tag is rejected.
        self.shared_reader_dedup = config.getboolean("shared_reader_dedup", True)
        self._slot_uid: Dict[int, str] = {}
        # Restore factory identify after each read; unset, only when the unit
        # leaves the factory autostage on (see probe_restore_identify).
        self._restore_identify = config.getboolean("restore_identify", None)
        self.ace2_name = config.get("ace2_object", "AFC_ACE2")
        # "lane1:0, lane2:1" -> {lane_name: physical slot}
        self._lane_slot = lane_slots(config)

        # Scanner lanes: ACE_RFID_SCAN reads a presented tag on the lane's reader
        # and stages it as the next spool id. Each needs a slot in lane_slot_map.
        self._scanner_lanes = set()
        for n in (config.get("scanner_lanes", "") or "").split(","):
            n = n.strip()
            if n:
                self._scanner_lanes.add(n)
        self.scan_seconds = config.getfloat("scan_seconds", 30.0, minval=1.0)
        self.scan_interval = config.getfloat("scan_interval", 0.3, minval=0.05)
        # A scan accepts a UID only after this many consecutive matching decodes,
        # so a stray read can't pick the wrong Spoolman spool.
        self.scanner_confirm_reads = config.getint("scanner_confirm_reads", 2, minval=1)

        self.afc: Optional["afc"] = None
        self.ace2: Optional[Any] = None
        self.printer.register_event_handler("klippy:ready", self._on_ready)
        self.printer.register_event_handler("afc_ace:post_insert", self._on_post_insert)
        self._assist_slots: Optional[Tuple[int, ...]] = None
        self.printer.register_event_handler("afc_ace:stage_probe_begin", self._stage_probe_begin)
        self.printer.register_event_handler("afc_ace:stage_probe_end", self._stage_probe_end)
        # No digit in the command names: Klipper parses a token like "ACE2" as a
        # G/M-style command ("Unknown command ACE2").
        self.gcode.register_command("ACE_RFID_READ", self.cmd_ACE_RFID_READ,
                                    desc=self.cmd_ACE_RFID_READ_help)
        self.gcode.register_command("ACE_RFID_SCAN", self.cmd_ACE_RFID_SCAN,
                                    desc=self.cmd_ACE_RFID_SCAN_help)
        self.gcode.register_command("ACE_RFID_BLOCKS", self.cmd_ACE_RFID_BLOCKS,
                                    desc=self.cmd_ACE_RFID_BLOCKS_help)
        register_rfid_scan(self.printer).add_reader(self)

    def _register_writers(self) -> None:
        """
        Offer each slot's reader to the shared tag writer (AFC_RFID_WRITE).

        Registered per slot, since a blank sticker is held against one slot's
        antenna. A write takes the reader from the firmware as a read does:
        the identify loop would tear a multi-page write apart.
        """
        for slot in range(self.ace2.SLOTS_PER_UNIT):
            register_reader(
                self.printer, f"ace2:slot{slot}", f"ACE2 Pro slot {slot}",
                self, lambda s=slot: self._slot_link(s),
                prepare=lambda link, s=slot: self._claim_reader(link, s),
                release=lambda link, s=slot: self._release_reader(link, s),
                stage_around=lambda ln, body, gcmd, s=slot: self._stage_write_around(
                    ln, s, body),
                serves=lambda ln, s=slot: self._physical_slot(ln) == s)

    def _on_ready(self) -> None:
        """
        Resolve AFC, the shared keys and the ACE 2 at klippy:ready, and offer the
        slots' readers to the tag writer.
        """
        self.afc = self.printer.lookup_object("AFC", None)
        (self.bambu_master_key, self.creality_key,
         self.creality_encryption_key) = resolve_rfid_keys(
            self.printer, self.bambu_master_key, self.creality_key,
            self.creality_encryption_key)
        # The one ace2_object names, else the first ACE 2.
        self.ace2 = (self.printer.lookup_object(self.ace2_name, None)
                     or next((unit for _, unit in self.printer.lookup_objects("AFC_ACE2")), None))
        if self.ace2 is None:
            self.logger.warning("ACE2 object not found; RFID disabled")
            return
        self.logger.info(f"ACE2 RFID bound to {self.ace2.name}")
        self._register_writers()

    @property
    def skip_factory_autostage(self) -> bool:
        """
        Whether the unit skips the factory autostage (its skip_factory_autostage).

        :return bool: True when AFC stages inserts itself, or there is no unit
        """
        return (self.ace2 is None
                or bool(self.ace2.skip_factory_autostage))

    @property
    def probe_restore_identify(self) -> bool:
        """
        Whether a read puts the factory identify back on afterwards:
        restore_identify when set, else only when the factory autostage is in
        use, or the next insert would not autostage.

        :return bool: True to re-enable identify after a read
        """
        if self._restore_identify is not None:
            return self._restore_identify
        return not self.skip_factory_autostage

    def _slot_for_lane(self, lane_name: str) -> Optional[int]:
        """
        Resolve the physical reader slot for a lane.

        Prefers the ACE unit's own slot map, so a stale lane_slot_map can't
        point a read at the wrong reader.

        :param lane_name: AFC lane name
        :return Optional[int]: slot index, None when unmapped
        """
        return self._physical_slot(lane_name)

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        Report the lane->slot map and the per-lane last-read records.

        :param eventtime: Reactor event time (unused; kept for the status API).
        :return dict: The lane_slot_map and last_reads records.
        """
        return {
            "lane_slot_map": dict(self._lane_slot),
            "last_reads": self.last_reads_status(),
        }

    def _new_link(self, reg_idx: int, power_index: Optional[int] = None) -> _Ace2RegLink:
        """
        Build a register link to one of this unit's readers.

        :param reg_idx: reader chip-select index
        :param power_index: reader-pair index for the power command
        :return _Ace2RegLink: the link
        """
        return _Ace2RegLink(self.ace2, reg_idx, power_index=power_index,
                            reg_timeout=self.read_reg_timeout)

    def _slot_link(self, slot: int) -> _Ace2RegLink:
        """
        Build a register link to a slot's reader.

        :param slot: physical slot
        :return _Ace2RegLink: the link
        """
        return self._new_link(self._reg_index(slot), power_index=slot >> 1)

    @staticmethod
    def _poll_tag(tags: MifareClassic, is_excluded: Callable[[str], bool],
                  wake: bool = False) -> Optional[str]:
        """
        Name a tag that came to the reader. Polled while a spool turns, so an
        answer that got lost stays silent.

        :param tags: the reader, whose list_tags() ran before
        :param is_excluded: predicate for UIDs to pass over
        :param wake: True to ask the tags too that were there before
        :return Optional[str]: UID hex, None when no other tag came
        """
        try:
            uid = tags.next_tag(wake)
        except Exception:
            return None
        return None if uid is None or is_excluded(uid) else uid

    def _read_tag(self, link: Any, is_excluded: Optional[Callable[[str], bool]] = None,
                  seen: Optional[List[Any]] = None, dump_blocks: Any = None) -> Optional[dict]:
        """
        Run read_tag with all configured brand keys (Bambu and Creality).

        :param link: register link to the reader
        :param is_excluded: predicate for UIDs to halt instead of decoding
        :param seen: list that collects every UID seen, when given
        :param dump_blocks: MIFARE blocks to dump raw, when given
        :return Optional[dict]: decoded tag, or None when nothing read
        """
        return read_tag(link, bambu_master_key=self.bambu_master_key,
                        creality_key=self.creality_key,
                        creality_encryption_key=self.creality_encryption_key,
                        is_excluded=is_excluded, seen=seen, dump_blocks=dump_blocks)

    def read_slot(self, slot: int, reg_slot: Optional[int] = None,
                  dump_blocks: Any = None) -> Optional[dict]:
        """
        Read the tag on a physical slot (0..3).

        Two readers cover the four slots, so the reader index is ``slot >> 1``.
        The host owns the reader for the read: it stops the firmware identify
        loop (which power-cycles the reader and breaks an encrypted Bambu read),
        powers the reader via the firmware command (0x52), reads, then restores
        power-off and identify.

        :param slot: physical slot
        :param reg_slot: diagnostic reg index override, powering that same reader
        :param dump_blocks: MIFARE blocks to dump raw, when given
        :return Optional[dict]: raw tag dict, or None when nothing read
        """
        link = self._slot_link(slot) if reg_slot is None else self._new_link(reg_slot)
        with self._host_reader(link, slot):
            # Halt the sibling's parked tag so this slot's own tag is read.
            excluder = self._probe_excluder(slot)
            tag = self._read_tag(link, is_excluded=excluder, dump_blocks=dump_blocks)
            uid = (tag or {}).get("uid")
            if (uid is not None
                and self._sibling_ruled_out(slot)):
                self._slot_uid[slot] = uid
            return tag

    def _claim_reader(self, link: _Ace2RegLink, slot: int) -> None:
        """
        Take a slot's reader from the firmware: stop its identify loop, which
        power-cycles the reader, on both slots of the pair, and power it.

        :param link: register link to the reader
        :param slot: physical slot
        """
        for s in (slot & ~1, slot | 1):
            link.set_rfid_enable(s, False)
        self._dwell(0.1)
        link.reader_power(True)
        self._dwell(0.1)

    def _release_reader(self, link: _Ace2RegLink, slot: int) -> None:
        """
        Give a slot's reader back to the firmware. Best-effort: a wedged link
        must not hide what the reader was used for or add another failure.

        :param link: register link to the reader
        :param slot: physical slot
        """
        try:
            link.reader_power(False)
        except Exception:
            self.logger.error("ACE2 RFID: reader power-off failed",
                              traceback=traceback.format_exc())
        # Identify stays off for skip_factory_autostage, else the next
        # insert would autostage.
        if not self.probe_restore_identify:
            return
        for s in (slot & ~1, slot | 1):
            try:
                link.set_rfid_enable(s, True)
            except Exception:
                self.logger.error("ACE2 RFID: re-enable identify failed",
                                  traceback=traceback.format_exc())

    @contextlib.contextmanager
    def _host_reader(self, link: _Ace2RegLink, slot: int) -> Iterator[None]:
        """
        Let the host drive a slot's reader while the body runs.

        :param link: register link to the reader
        :param slot: physical slot
        :return Iterator[None]: a context manager
        """
        try:
            self._claim_reader(link, slot)
            yield
        finally:
            self._release_reader(link, slot)

    def _dwell(self, seconds: float) -> None:
        """
        Yield to the reactor for a short settle delay.

        :param seconds: how long to wait
        """
        self.reactor.pause(self.reactor.monotonic() + seconds)

    def read_lane(self, lane_name: str, gcmd: AFCGcmd,
                  next_spool: Optional[int] = None) -> Optional[dict]:
        """
        Read the tag on the reader slot mapped to the given lane and, when
        that lane exists in AFC, apply the tag's filament to it. Raises a command
        error if the lane has no slot mapped (set lane_slot_map).

        :param lane_name: Name of the AFC lane to read the tag for
        :param gcmd: command context the spool assignment is run through
        :param next_spool: spool set for the insert this read belongs to, which the lane keeps
        :return dict: Tag data that was read, or None when no tag is present
        """
        slot = self._slot_for_lane(lane_name)
        if slot is None:
            error_str = f"lane {lane_name!r} has no ACE2 reader slot (set lane_slot_map)"
            raise self.printer.command_error(error_str)
        tag = self.read_slot(slot)
        if not tag:
            self.logger.info(f"ACE2 RFID: no tag read on slot {slot}")
            return None
        lane = None
        if self.afc is not None:
            lane = self.afc.lanes.get(lane_name) if hasattr(self.afc, "lanes") else None
        if lane is not None:
            self.apply_to_lane(lane, tag, gcmd=gcmd, keep=self._next_spool_stays(lane, next_spool))
        return tag

    def _scan_slot(self, slot: int, duration: float, lane_name: str = "") -> Optional[dict]:
        """
        Power the slot's reader and read repeatedly for up to ``duration`` seconds.

        The tag is read at rest, so it must be presented within the antenna's
        range. The first sight of the tag shows a "hold the spool" popup,
        dismissed on a timeout or replaced by the result notification.

        :param slot: physical slot
        :param duration: how long to scan, seconds
        :param lane_name: label for the popup
        :return Optional[dict]: the confirmed tag, or None
        """
        link = self._slot_link(slot)
        lane_name = lane_name or f"slot {slot}"
        excluder = self._probe_excluder(slot)
        seen_uids: Dict[str, bool] = {}
        cand_uid = None
        streak = 0
        detected_shown = False
        with self._host_reader(link, slot):
            if (not self._sibling_ruled_out(slot)
                and len(MifareClassic(Mfrc522(link)).list_tags()) > 1):
                sibling = getattr(self._lane_at_slot(slot ^ 1), "name", f"slot {slot ^ 1}")
                self.gcode.respond_info(
                    f"ACE2 RFID scan: {sibling}'s tag is at the reader it shares with "
                    f"{lane_name} too. Turn {sibling}'s spool about a quarter turn by hand and "
                    f"scan again.")
                return None
            deadline = self.reactor.monotonic() + duration
            while self.reactor.monotonic() < deadline:
                seen: List[Any] = []
                try:
                    tag = self._read_tag(link, is_excluded=excluder, seen=seen)
                except Exception:
                    self.logger.error("ACE2 RFID scan: read error",
                                      traceback=traceback.format_exc())
                    tag = None
                for h, _s, _e in seen:
                    seen_uids.setdefault(h, False)
                # First sight of the presented tag: ask the user to hold it
                # steady while the confirmation reads complete. Once per scan.
                if (not detected_shown
                    and (any(not e for _h, _s, e in seen)
                         or (tag
                             and tag.get("uid")))):
                    prompt_hold_spool(self.gcode.respond_raw, lane_name)
                    detected_shown = True
                # Only trust a full decode, and only once the same UID has decoded
                # scanner_confirm_reads times in a row, so a stray tag can't win.
                if (tag
                    and tag.get("filament")):
                    uid = tag.get("uid")
                    if uid == cand_uid:
                        streak += 1
                    else:
                        cand_uid, streak = uid, 1
                    if streak >= self.scanner_confirm_reads:
                        return tag
                    self._dwell(self.scan_interval)
                    continue
                cand_uid, streak = None, 0
                if (tag
                    and tag.get("uid")):
                    seen_uids[tag["uid"]] = True
                self._dwell(self.scan_interval)
        # Diagnostic: report exactly what the antenna saw so a misread UID
        # (differs from another reader) or a decode-that-never-completes is
        # visible instead of a bare "no tag".
        if seen_uids:
            saw = ", ".join(
                f"{h}{' (uid-only, no decode)' if v else ''}"
                for h, v in sorted(seen_uids.items()))
            self.logger.info(f"ACE2 RFID scan: no full decode; saw UID(s) {saw}")
        # Nothing to report -> close the "hold the spool" popup (on success
        # the result notification replaces it instead).
        if detected_shown:
            dismiss_prompt(self.gcode.respond_raw)
        self.logger.info(f"ACE2 RFID scan: no tag on {lane_name} in {duration:.0f}s")
        return None

    def scan_lane(self, lane_name: str, seconds: Optional[float] = None, *,
                  gcmd: AFCGcmd) -> Optional[dict]:
        """
        Scan the lane's reader for a presented tag and stage it as the next spool id.

        The next lane load consumes it, like the U1 scanner; it is not applied to
        the scanner lane itself.

        :param lane_name: the scanner lane
        :param seconds: how long to scan, defaults to scan_seconds
        :param gcmd: command context the spool staging is run through
        :return Optional[dict]: the tag read, or None
        """
        slot = self._slot_for_lane(lane_name)
        if slot is None:
            error_str = f"lane {lane_name!r} has no ACE2 reader slot (set lane_slot_map)"
            raise self.printer.command_error(error_str)
        duration = self.scan_seconds if seconds is None else float(seconds)
        tag = self._scan_slot(int(slot), duration, lane_name=lane_name)
        if not tag:
            return None
        lane = self.afc.lanes.get(lane_name)
        slot_info = self._map(tag)
        self.record_tag_read(lane_name, slot_info)
        spool: Dict[str, Any] = {}
        sync_rfid_to_spoolman(self.afc, lane, slot_info, self.logger, "ACE2 RFID scan",
                              allow_create=self._resolve_auto_create(lane), set_next=True,
                              reactor=self.reactor,
                              on_done=lambda: self._scan_done(slot_info, lane_name, spool),
                              spool_out=spool, gcmd=gcmd)
        return tag

    def _scan_done(self, slot_info: dict, lane_name: str, spool: dict) -> None:
        """
        Report a scan once Spoolman answered: the tag, and the spool it staged if any.

        :param slot_info: the decoded tag
        :param lane_name: the scanner lane
        :param spool: Spoolman's record of the staged spool, empty when the scan staged none
        """
        self._notify_scan(slot_info, lane_name, spool)
        tag = f"uid={slot_info['uid']} type={slot_info['material']}"
        if spool:
            result = f"staged next spool from {lane_name}, {tag} (spool #{spool.get('id')})"
        else:
            result = f"read {tag} on {lane_name}, but staged no spool for the next load"
        self.gcode.respond_info(f"ACE2 RFID scan: {result}")

    def _spool_details(self, slot_info: dict, spool: dict) -> dict:
        """
        Build the richest spool description available for the scan popup.

        Prefers the matched Spoolman spool's record (complete even when the tag
        read only got the UID), falling back to the tag decode.

        :param slot_info: the decoded tag
        :param spool: the matched spool's Spoolman record, empty when there is none
        :return dict: brand, material, color, diameter, temps, weight and name
        """
        d = {
            "brand": slot_info.get("brand", ""),
            "material": slot_info.get("material", ""),
            "color": (slot_info.get("color_hex", "") or "").lstrip("#"),
            "diameter": slot_info.get("diameter"),
            "ext": slot_info.get("extruder_temp"),
            "bed": slot_info.get("bed_temp"),
            "weight": slot_info.get("weight_g"),
            "name": "",
        }
        fil = spool.get("filament") or {}
        vendor = (fil.get("vendor") or {}).get("name")
        d["name"] = fil.get("name") or d["name"]
        d["brand"] = vendor or d["brand"]
        d["material"] = fil.get("material") or d["material"]
        d["color"] = (fil.get("color_hex") or d["color"] or "").lstrip("#")
        d["diameter"] = fil.get("diameter") or d["diameter"]
        d["ext"] = fil.get("settings_extruder_temp") or d["ext"]
        d["bed"] = fil.get("settings_bed_temp") or d["bed"]
        rem = spool.get("remaining_weight")
        d["weight"] = rem if rem is not None else (fil.get("weight") or d["weight"])
        return d

    def _notify_scan(self, slot_info: dict, lane_name: str, spool: dict) -> None:
        """
        Show a popup and console summary of the scanned spool, like the U1 scanner.

        Enriched from the matched Spoolman spool. Best-effort: the popup never
        faults the scan.

        :param slot_info: the decoded tag
        :param lane_name: the scanner lane, for the title
        :param spool: the matched spool's Spoolman record, empty when there is none
        """
        try:
            d = self._spool_details(slot_info, spool)
            color = d["color"]
            name = d["name"] or build_filament_name(d["brand"], d["material"],
                                                    slot_info.get("sub_type", ""))
            lines = []
            if name:
                lines.append(f"Name: {name}")
            if d["brand"]:
                lines.append(f'Brand: {d["brand"]}')
            if d["material"]:
                lines.append(f'Material: {d["material"]}')
            if color:
                lines.append(f"Color: #{color}")
            if d["diameter"]:
                lines.append(f'Diameter: {d["diameter"]}mm')
            if d["ext"]:
                lines.append(f'Nozzle temp: {d["ext"]}°C')
            if d["bed"]:
                lines.append(f'Bed temp: {d["bed"]}°C')
            if d["weight"]:
                lines.append(f'Remaining: {round(float(d["weight"]))}g')
            if spool:
                lines.append(f"Spoolman ID: {spool.get('id')}")
            if not lines:
                lines.append(f'uid: {slot_info.get("uid", "")}')
            title = f"Spool Scanned on {lane_name}" if lane_name else "Spool Scanned"
            body = "\n  ".join(lines)
            self.gcode.respond_info(f"{title}:\n  {body}")
            respond = self.gcode.respond_raw
            respond(f"// action:prompt_begin {title}")
            for pl in lines:
                respond(f"// action:prompt_text {pl}")
            respond("// action:prompt_footer_button "
                    "OK|RESPOND TYPE=command MSG=action:prompt_end|info")
            respond("// action:prompt_show")
            self.reactor.register_callback(lambda e: self.gcode.respond_raw("// action:prompt_end"),
                                           self.reactor.monotonic() + 10.0)
        except Exception as e:
            log_fault(self.logger, f"ACE2 RFID scan: notification error: {e}")

    def _on_post_insert(self, lane: "AFCLane") -> None:
        """
        Auto-read the tag after ``afc_ace:post_insert`` fed a new spool to the hub.

        The feed spun the tag past the reader. The read is deferred onto the
        reactor and best-effort, so it never blocks or faults the insert path.

        :param lane: the lane that was inserted
        """
        if self.disable_rfid:
            return
        name = getattr(lane, "name", None)
        slot = None if name is None else self._physical_slot(name)
        if (slot is not None
            and not lane.loaded_to_hub):
            # Not staged, so no scan forgot the last spool's UID.
            self._slot_uid.pop(int(slot), None)
        # When stage_read is on, the tag is read during staging (stage_probe*),
        # so skip the after-staging read to avoid a redundant reader-power cycle.
        if (self.stage_read
            or not self.read_on_insert):
            return
        if (name is None
            or not self._rfid_enabled(name)):
            return
        # The unit forgets the spool set for this insert once the event returns.
        next_spool = lane._afc_staged_spool_id
        self.reactor.register_callback(
            lambda et: self._auto_read(name, gcmd="callback", next_spool=next_spool))

    def _apply_untagged_defaults(self, lane: Any) -> None:
        """
        Give a spool with no readable tag AFC's default material and color.

        On an ACE 2 the insert leaves the lane's filament to this module:
        AFC_ACE clears it and skips the V1 path's defaults, since the tag read
        here is meant to fill it. So every way an insert can end without a
        decoded tag has to land here, or the lane is left blank. Only fields
        still unset are filled, so a remembered spool's values stand.

        :param lane: the lane, or its name
        """
        afc = self.afc
        if afc is None:
            return
        if isinstance(lane, str):
            lane = getattr(afc, "lanes", {}).get(lane)
        elif hasattr(afc, "lanes"):
            lane = afc.lanes.get(getattr(lane, "name", None), lane)
        if lane is None:
            return
        try:
            before = (getattr(lane, "material", None), getattr(lane, "color", None))
            apply_filament_defaults(lane, {}, afc_defaults={
                "default_material_type": getattr(afc, "default_material_type", None),
                "default_color": getattr(afc, "default_color", None)})
            after = (getattr(lane, "material", None), getattr(lane, "color", None))
            if after == before:
                return
            unit = getattr(lane, "unit_obj", None)
            if (unit is not None
                and hasattr(unit, "lane_illuminate_spool")):
                unit.lane_illuminate_spool(lane)
            afc.save_vars()
            self.logger.info(f"ACE2 RFID: {lane.name} has no readable tag; AFC defaults applied "
                             f"(material {after[0] or '-'}, color {after[1] or '-'})")
        except Exception:
            self.logger.error("ACE2 RFID: applying defaults failed",
                              traceback=traceback.format_exc())

    def _auto_read(self, name: str, gcmd: AFCGcmd, next_spool: Optional[int] = None) -> None:
        """
        Read the lane's tag, retrying a few times to catch the tag as the
        spool settles. Stops on the first successful read.

        :param name: lane name
        :param gcmd: command context the spool assignment is run through
        :param next_spool: spool set for this insert, which the lane keeps
        """
        for attempt in range(self.read_on_insert_attempts):
            try:
                tag = self.read_lane(name, gcmd=gcmd, next_spool=next_spool)
            except self.printer.command_error as e:
                self.logger.info(f"ACE2 RFID auto-read {name}: {e}")
                return
            except Exception:
                self.logger.error(f"ACE2 RFID auto-read failed for {name}",
                                  traceback=traceback.format_exc())
                tag = None
            if tag:
                if not tag.get("filament"):
                    self._apply_untagged_defaults(name)
                return
            if (attempt < self.read_on_insert_attempts - 1
                and self.read_on_insert_delay):
                self.reactor.pause(self.reactor.monotonic() + self.read_on_insert_delay)
        self.logger.info(
            f"ACE2 RFID auto-read {name}: no tag after {self.read_on_insert_attempts} attempts")
        self._apply_untagged_defaults(name)

    def scan_command(self, lane: Any) -> Optional[Tuple[str, bool]]:
        """
        AFC_RFID_SCAN's read of a lane: AFC_ACE_RFID_RESCAN turns the spool past the reader, so
        not on the lane in the toolhead.

        :param lane: an AFC lane, of any unit
        :return Optional[tuple]: the command and whether it can run now, None when the lane has
            no slot or its reads are off
        """
        if (self.disable_rfid
            or self._physical_slot(lane.name) is None
            or not self._rfid_enabled(lane.name)):
            return None
        return (f"AFC_ACE_RFID_RESCAN UNIT={lane.unit_obj.name} LANE={lane.name}",
                not getattr(lane, "tool_loaded", False))

    def _physical_slot(self, name: str) -> Optional[int]:
        """
        Return the lane's ACE slot.

        Uses the ACE's own map when available (correct for motion and reader),
        else the lane_slot_map override.

        :param name: lane name
        :return Optional[int]: physical slot, or None when unmapped
        """
        sm = getattr(self.ace2, "_slot_map", None)
        if (isinstance(sm, dict)
            and name in sm):
            return sm[name]
        return self._lane_slot.get(name)

    def _reg_index(self, slot: int) -> int:
        """
        Return the MFRC522 chip-select index for a physical slot's reg r/w.

        The reader pair (slot>>1) by default; the slot itself when
        reader_reg_per_slot is set.

        :param slot: physical slot
        :return int: chip-select index
        """
        return int(slot) if self.reader_reg_per_slot else (int(slot) >> 1)

    def _rfid_enabled(self, name: str) -> bool:
        """
        Whether RFID reads run for this lane.

        A configured lane_slot_map is an explicit allow-list; with no map every
        lane the ACE unit knows about is enabled.

        :param name: lane name
        :return bool: True when reads run for the lane
        """
        if self._lane_slot:
            return name in self._lane_slot
        sm = getattr(self.ace2, "_slot_map", None)
        return (isinstance(sm, dict)
                and name in sm)

    def _lane_at_slot(self, slot: int) -> Optional["AFCLane"]:
        """
        Return the AFC lane mapped to a physical slot.

        Checks the ACE's slot map, then lane_slot_map.

        :param slot: physical slot
        :return Optional[AFCLane]: the lane, or None
        """
        if (self.afc is None
            or not hasattr(self.afc, "lanes")):
            return None
        sm = getattr(self.ace2, "_slot_map", None)
        maps = [sm] if isinstance(sm, dict) else []
        maps.append(self._lane_slot)
        for m in maps:
            for lname, s in m.items():
                if int(s) == int(slot):
                    lane = self.afc.lanes.get(lname)
                    if lane is not None:
                        return lane
        return None

    def _sibling_present(self, slot: int) -> bool:
        """
        Whether the shared-reader sibling slot has a spool inserted.

        Assumes present when unknown, so dedup still guards against duplicates.

        :param slot: the sibling's physical slot
        :return bool: True when a spool is, or may be, present
        """
        lane = self._lane_at_slot(slot)
        if lane is None:
            return True
        return bool(getattr(lane, "prep_state", True))

    def _is_sibling_tag(self, slot: int, uid: str) -> bool:
        """
        Whether a tag belongs to the slot that shares this one's reader.

        True when this session already read that UID on the sibling slot and the
        sibling still holds a spool, so assigning it here would duplicate it.

        :param slot: slot being read
        :param uid: UID hex just read
        :return bool: True when the UID is the sibling's
        """
        sibling = slot ^ 1
        return (self.shared_reader_dedup
                and self._slot_uid.get(sibling) == uid
                and self._sibling_present(sibling))

    def _sibling_ruled_out(self, slot: int) -> bool:
        """
        Whether a tag at a slot's reader is that slot's unless it is known to
        be the sibling's: the sibling holds no spool, or its tag is known.

        :param slot: physical slot
        :return bool: False when a tag there may be the sibling's
        """
        sibling = slot ^ 1
        return (not self._sibling_present(sibling)
                or (self.shared_reader_dedup
                    and sibling in self._slot_uid))

    def _sibling_may_turn(self, slot: int) -> bool:
        """
        Whether the sibling's spool may turn while this slot's does: a print
        pulls filament off the one in the toolhead.

        :param slot: physical slot
        :return bool: True when a tag that moves may be the sibling's
        """
        return (self._is_printing()
                and getattr(self._lane_at_slot(slot ^ 1), "tool_loaded", False))

    def _stage_probe_begin(self, lane: "AFCLane", ctx: dict, gcmd: AFCGcmd) -> None:
        """
        Read an inserted spool's tag when ``afc_ace:stage_probe_begin`` fires,
        on the way to the hub.

        The lane feeds at stage_scan_speed until its own tag is found and read
        at rest, stage_scan_dist at the most. It never goes back past where the
        insert left it, or the unit's gear could lose the filament. Sets
        ``ctx['fed']``, how far on the lane stands then, so the unit stages the
        rest at full speed.

        :param lane: the lane being staged
        :param ctx: shared staging context, updated in place
        :param gcmd: command context of the load that fired the event
        """
        slot = self._physical_slot(lane.name)
        if slot is None:
            return
        # Another spool is in the slot now.
        self._slot_uid.pop(slot, None)
        # RFID off: the unit stages the lane in one feed, no scan, no reads.
        if (not self.stage_read
            or self.disable_rfid
            or not self._rfid_enabled(lane.name)):
            return
        way = ctx["initial"] + lane.dist_hub
        dist = min(self.stage_scan_dist, way)
        turn = _SpoolTurn(self.ace2, slot, room=(0.0, way))
        tag = None
        ctx["active"] = True
        # Only the reader's two slots: a print may need another one's. Back on
        # at stage_probe_end, once the lane is staged.
        self._suppress_assist((slot, slot ^ 1))
        try:
            tag, _ = self._turn_and_read(lane.name, slot, turn, dist, self.stage_scan_speed)
            if tag:
                self._slot_uid[slot] = tag["uid"]
                keep = self._next_spool_stays(lane, lane._afc_staged_spool_id)
                self.apply_to_lane(lane, tag, gcmd=gcmd, keep=keep)
        except StageError as e:
            self.logger.info(f"ACE2 RFID {lane.name}: {e}")
        except Exception:
            self.logger.error(f"ACE2 RFID: reading {lane.name}'s tag at the insert failed",
                              traceback=traceback.format_exc())
        # When the unit can't say how far it went, count all of it: the lane
        # must not be fed past the hub.
        ctx["fed"] = dist if turn.pos is None else max(0.0, turn.pos)
        ctx["done"] = tag is not None
        ctx["removed"] = tag is None and self.ace2._slot_reports_empty(slot)
        if not (tag or ctx["removed"]):
            self._apply_untagged_defaults(lane)

    def _stage_probe_end(self, lane: "AFCLane", ctx: dict) -> None:
        """
        Let feed assist run again after ``afc_ace:stage_probe_end`` (the whole
        staging feed).

        :param lane: the lane that was staged
        :param ctx: shared staging context (unused)
        """
        # Another ACE 2 may have staged it while this one reads a tag.
        if self._rfid_enabled(lane.name):
            self._restore_assist()

    def _suppress_assist(self, slots: Sequence[int]) -> None:
        """
        Stop feed assist on the given slots and keep the watchdog from starting
        it until _restore_assist (mirrors AFC_ACE_FEED_ASSIST ENABLE=0).

        :param slots: physical slots to stop assist on
        """
        ace2 = self.ace2
        held = ace2._assist_suppressed
        # A slot AFC_ACE_FEED_ASSIST turned off stays off afterwards.
        self._assist_slots = tuple(s for s in slots if s not in held)
        for s in slots:
            held.add(s)
            try:
                if s in ace2._feed_assist_active:
                    ace2._stop_feed_assist(s)
                else:
                    ace2._ace.stop_feed_assist_sync(s)
                self.logger.debug(f"ACE2 RFID: feed assist stopped on slot {s}")
            except Exception:
                self.logger.error(f"ACE2 RFID: failed to stop feed assist on slot {s}",
                                  traceback=traceback.format_exc())

    def _restore_assist(self) -> None:
        """
        Let the ACE's watchdog run feed assist again on the slots we held it off.
        """
        for s in self._assist_slots or ():
            self.ace2._assist_suppressed.discard(s)
            self.logger.debug(f"ACE2 RFID: feed assist restored on slot {s}")
        self._assist_slots = None

    def _probe_excluder(self, slot: int) -> Optional[Callable[[str], bool]]:
        """
        Build a ``uid_hex -> bool`` predicate that flags the sibling's tag.

        Passed into read_tag so a neighbor tag is halted, not decoded, and this
        lane's own tag is read instead.

        :param slot: slot being read
        :return Optional[Callable[[str], bool]]: the predicate, or None when
            there is nothing to exclude
        """
        if (not self.shared_reader_dedup
            or slot ^ 1 not in self._slot_uid):
            return None
        return lambda uid: self._is_sibling_tag(slot, uid)

    def _is_printing(self) -> bool:
        """
        Whether AFC reports a print in progress.

        :return bool: True while printing
        """
        return bool(self.afc.function.is_printing())

    #: A tag that turns with its spool is away from the reader after this much
    #: filament, whether the spool is full or nearly empty.
    TAG_GONE_MM = 80.0
    #: The feed runs on while a tag that came is named. So many seconds of the
    #: feed back, the tag stands in the middle of the reader's field.
    TAG_NAMING_S = 0.7
    #: The read at rest's search around the spot the tag was seen at: step size
    #: and how far either way it looks (mm of filament).
    SEEK_STEP_MM = 5.0
    SEEK_SPAN_MM = 30.0

    def _turn_and_read(self, lane_name: str, slot: int, turn: _SpoolTurn, dist: float,
                       speed: float, back: float = 0.0,
                       hold: Optional[Callable[[Callable[[str], bool]], Any]] = None
                       ) -> Tuple[Optional[dict], bool]:
        """
        Turn a lane's spool until its own tag is at the reader, and read it at
        rest. The lane stays where that ends.

        :param lane_name: the lane, for the log
        :param slot: its physical slot
        :param turn: moves the lane
        :param dist: how far to feed for the tag at the most, mm
        :param speed: the feed speed past the reader, mm/s
        :param back: how far to wind back first, mm
        :param hold: run with the tag at rest in the field, which then does not
            have to decode
        :return tuple: (the tag read at rest, or None; whether one of the tags
            is the lane's)
        """
        def log(msg: str) -> None:
            """
            Log one step of the scan to AFC.log.

            :param msg: step text
            """
            self.logger.info(f"ACE2 RFID {lane_name}: {msg}")

        link = self._slot_link(slot)
        with self._host_reader(link, slot):
            if back:
                log(f"the way to its toolhead is taken, winding back {back:.0f}mm first")
                turn.go_to(-back)
            own = self._find_own_tag(slot, MifareClassic(Mfrc522(link)), turn, dist, speed, log)
            if own is None:
                return None, False

            def others(uid: str) -> bool:
                """
                Whether a tag is not the lane's.

                :param uid: UID hex
                :return bool: True to pass it over
                """
                return uid != own

            tag = self._read_at_rest(link, turn, speed, others, log, need_decode=hold is None)
            if (tag
                and hold is not None):
                log(f"holding tag {own} at the reader for the write")
                hold(others)
            return tag, True

    def _find_own_tag(self, slot: int, tags: MifareClassic, turn: _SpoolTurn, dist: float,
                      speed: float, log: Callable[[str], None]) -> Optional[str]:
        """
        Turn a lane's spool until it is known which tag is the lane's, and end
        with that one at the reader.

        Two slots share a reader, and only this lane's tag moves with it.
        Unless the sibling is ruled out, every tag seen is noted, and the one
        that is gone TAG_GONE_MM away from there went along with the spool.
        When they are all still there, they stand still, and the next tag to
        come is the lane's.

        :param slot: the lane's physical slot
        :param tags: its reader
        :param turn: moves the lane
        :param dist: how far to feed at the most, mm
        :param speed: the feed speed past the reader, mm/s
        :param log: step logger
        :return Optional[str]: UID hex, None when no tag is the lane's for sure
        """
        start = turn.pos
        end = start + dist
        # A fifth more than it takes, since a move ends a little short.
        away = 1.2 * self.TAG_GONE_MM
        #: where the lane stood as each tag was seen, mm
        spots: Dict[str, float] = {}
        coming: List[str] = []

        def known(uid: str) -> bool:
            """
            Whether a tag is noted already, or known to be the sibling's.

            :param uid: UID hex
            :return bool: False for a new tag
            """
            return (uid in spots
                    or self._is_sibling_tag(slot, uid))

        def comes() -> bool:
            """
            Whether a new tag came to the reader.

            :return bool: True to stop the feed
            """
            uid = self._poll_tag(tags, known)
            if uid is not None:
                coming.append(uid)
            return bool(coming)

        next_is_ours = self._sibling_ruled_out(slot)
        # A sibling whose spool may turn can bring its tag at any time, so an
        # empty field says nothing about the next one.
        still = not self._sibling_may_turn(slot)
        spots.update({uid: start for uid in tags.list_tags() if not known(uid)})
        if (spots
            and next_is_ours):
            own = next(iter(spots))
            log(f"tag {own} is at the reader")
            return own
        if spots:
            log(f"tag {' and '.join(spots)} at the reader, turning the spool to see what goes "
                f"along with it")
        for _ in range(2 * MAX_FIELD_TAGS):
            last = max(spots.values(), default=start)
            goal = end
            if (not next_is_ours
                and (spots
                     or still)):
                # Near the end of the way there is more room to look from behind.
                on, back = min(away, end - last), min(away, last - start)
                goal = last + on if on >= back else last - back
            if abs(goal - turn.pos) <= turn.NEAR_MM:
                break
            if goal > turn.pos:
                turn.move(goal - turn.pos, speed, comes)
            else:
                turn.go_to(goal)
            spot = turn.pos
            gone: List[str] = []
            if coming:
                spot = max(start, spot - speed * self.TAG_NAMING_S)
            else:
                there = tags.list_tags()
                coming += [uid for uid in there if not known(uid)]
                gone = [uid for uid in spots if uid not in there]
            if (len(gone) == 1
                and not coming
                and not next_is_ours):
                log(f"tag {gone[0]} went along with the spool, going back to it")
                turn.go_to(spots[gone[0]])
                return gone[0]
            if (coming
                and next_is_ours):
                log(f"tag {coming[0]} came to the reader after {spot - start:.0f}mm")
                turn.go_to(spot)
                return coming[0]
            if (not coming
                and not gone
                and abs(turn.pos - last) >= self.TAG_GONE_MM
                and (spots
                     or still)):
                next_is_ours = True
            spots.update(dict.fromkeys(coming, spot))
            coming.clear()
        log(f"no tag of its own came to the reader in {turn.pos - start:.0f}mm")
        return None

    def _read_at_rest(self, link: _Ace2RegLink, turn: _SpoolTurn, speed: float,
                      excluded: Callable[[str], bool], log: Callable[[str], None],
                      need_decode: bool = True) -> Optional[dict]:
        """
        Read the tag at rest where the feed stopped for it, then step either
        way around that spot (SEEK_STEP_MM up to SEEK_SPAN_MM) until it reads.

        :param link: register link to the reader
        :param turn: moves the lane
        :param speed: speed of the steps, mm/s
        :param excluded: predicate for UIDs to ignore (the sibling's)
        :param log: step logger
        :param need_decode: False to settle for a tag that answers without
            decoding, such as a blank one about to be written
        :return Optional[dict]: the tag, or None
        """
        aim = turn.pos
        back, on = turn.room
        steps = [0.0]
        for k in range(1, int(self.SEEK_SPAN_MM / self.SEEK_STEP_MM) + 1):
            steps += [step for step in (k * self.SEEK_STEP_MM, -k * self.SEEK_STEP_MM)
                      if back <= aim + step <= on]
        for step in steps:
            turn.go_to(aim + step, speed)
            for _ in range(self.stage_read_hold_attempts):
                try:
                    tag = self._read_tag(link, is_excluded=excluded)
                except Exception:
                    tag = None
                if (tag
                    and (tag.get("filament")
                         or (not need_decode
                             and tag.get("uid")))):
                    if step:
                        log(f"read the tag {step:+.0f}mm from where it was seen")
                    return tag
                self._dwell(0.12)
        log("the tag was seen but did not read at rest")
        return None

    cmd_ACE_RFID_READ_help = "Read the ACE 2 Pro RFID tag for a lane (LANE=) or slot (SLOT=)"
    def cmd_ACE_RFID_READ(self, gcmd: "GCodeCommand") -> None:
        """
        Read the tag for a lane, or a raw slot for diagnostics, and report it.

        Responds with the decoded uid, type, brand, material and color. REG=
        overrides the MFRC522 chip-select index. Reader glitches are caught so a
        bad read never shuts Klipper down.

        Usage
        -------
        `ACE_RFID_READ [LANE=<name>] [SLOT=<n>] [REG=<n>]`

        Example
        -------
        ```
        ACE_RFID_READ LANE=lane1
        ```
        """
        try:
            lane_name = gcmd.get("LANE", None)
            # REG= overrides the MFRC522 chip-select index for diagnostics (map
            # which reg index reads which physical slot's tag). -1 = no override.
            reg_slot = gcmd.get_int("REG", -1)
            reg_slot = None if reg_slot < 0 else reg_slot
            if lane_name is not None:
                tag = self.read_lane(lane_name, gcmd=gcmd)
            else:
                slot = gcmd.get_int("SLOT", 0)
                tag = self.read_slot(slot, reg_slot=reg_slot)
        except self.printer.command_error:
            raise
        except Exception as e:
            # A serial timeout or reader glitch must never shut Klipper down.
            self.logger.error("ACE2 RFID read failed", traceback=traceback.format_exc())
            gcmd.respond_info(f"ACE2 RFID: read error: {e}")
            return
        if not tag:
            gcmd.respond_info("ACE2 RFID: no tag found")
            return
        f = tag.get("filament") or {}
        color = ""
        if f.get("color_argb") is not None:
            color = f'{(f.get("color_argb") or 0) & 0xFFFFFF:06x}'
        gcmd.respond_info(f'ACE2 RFID: uid={tag.get("uid", "")} type={tag.get("tag_type", "")} '
                          f'brand={f.get("manufacturer", "")} material={f.get("type", "")} '
                          f'color={color}')

    cmd_ACE_RFID_BLOCKS_help = ("Dump raw MIFARE blocks of a Bambu tag (LANE=/SLOT=, optional "
                                "BLOCKS=5,16), shows color count + second color for dual-color")
    def cmd_ACE_RFID_BLOCKS(self, gcmd: "GCodeCommand") -> None:
        """
        Dump raw MIFARE blocks of a Bambu tag to confirm dual color.

        Reads block 5 (primary color) and block 16 (color count @258, second
        color @260 in reversed ABGR) by default. Named to avoid the V1 unit's
        firmware AFC_ACE_RFID_DUMP.

        Usage
        -------
        `ACE_RFID_BLOCKS [LANE=<name>] [SLOT=<n>] [BLOCKS=5,16]`

        Example
        -------
        ```
        ACE_RFID_BLOCKS LANE=lane1 BLOCKS=5,16
        ```
        """
        lane_name = gcmd.get("LANE", None)
        blocks_str = gcmd.get("BLOCKS", "5,16")
        try:
            blocks = tuple(int(b) for b in blocks_str.replace(" ", "").split(",")
                           if b != "")
        except ValueError:
            gcmd.respond_info(f"ACE2 RFID DUMP: bad BLOCKS={blocks_str!r}")
            return
        try:
            if lane_name is not None:
                slot = self._slot_for_lane(lane_name)
                if slot is None:
                    error_str = f"lane {lane_name!r} has no ACE2 reader slot (set lane_slot_map)"
                    raise self.printer.command_error(error_str)
            else:
                slot = gcmd.get_int("SLOT", 0)
            tag = self.read_slot(int(slot), dump_blocks=blocks)
        except self.printer.command_error:
            raise
        except Exception as e:
            self.logger.error("ACE2 RFID dump failed", traceback=traceback.format_exc())
            gcmd.respond_info(f"ACE2 RFID DUMP: error: {e}")
            return
        if not tag:
            gcmd.respond_info("ACE2 RFID DUMP: no tag found")
            return
        raw = tag.get("raw_blocks") or {}
        lines = [f'ACE2 RFID DUMP: uid={tag.get("uid", "")} type={tag.get("tag_type", "")}']
        b5 = bytes.fromhex(raw[5]) if raw.get(5) else b""
        b16 = bytes.fromhex(raw[16]) if raw.get(16) else b""
        if len(b5) >= 4:
            lines.append(f"  block5 primary -> #{b5[0]:02x}{b5[1]:02x}{b5[2]:02x} (a={b5[3]:02x})")
        if len(b16) >= 8:
            count = b16[2] | (b16[3] << 8)
            a2, bb2, g2, r2 = b16[4], b16[5], b16[6], b16[7]
            lines.append(f"  block16 fmt={b16[0] | (b16[1] << 8):04x} color_count={count} "
                f"second(ABGR bytes)={a2:02x}{bb2:02x}{g2:02x}{r2:02x} -> #{r2:02x}{g2:02x}"
                f"{bb2:02x}")
            verdict = (f"DUAL-COLOR (count={count})" if count >= 2
                       else f"single color (count={count})")
            lines.append(f"  VERDICT: {verdict}")
        for b in blocks:
            lines.append(f'  raw block {b}: {raw.get(b, "(not read)")}')
        f = tag.get("filament") or {}
        if f.get("colors_argb"):
            lines.append("  decoded colors: "
                         + ", ".join(f"#{c & 0xFFFFFF:06x}"
                                     for c in f["colors_argb"]))
        gcmd.respond_info("\n".join(lines))

    #: How far a rescan feeds for a tag at the most, when DIST does not say: a
    #: little more than a turn of a full spool.
    RESCAN_DIST_MM = 700.0
    #: What a rescan leaves between the tip and the toolhead, or the slot when it
    #: winds back. The search around a tag's spot stays within it.
    RESCAN_MARGIN_MM = 50.0
    #: A feed moves a little less than it is told, so of the length staging fed
    #: this share is surely there.
    RESCAN_STAGED_SHARE = 0.95

    def rescan_lane(self, lane_name: str, gcmd: "GCodeCommand") -> None:
        """
        AFC_ACE_RFID_RESCAN on an ACE 2 lane: turn the spool past the reader
        and apply the tag it reads to the lane.

        1. Feed the lane on at SPEED (default stage_scan_speed), DIST at the
           most (default RESCAN_DIST_MM), until it is known which tag at the
           reader turns with its spool (see _find_own_tag). A lane whose way to
           the toolhead is taken winds back first (see _rescan_room).
        2. Read the tag at rest (see _read_at_rest).
        3. Go back to where the lane was, by the unit's encoder, and apply the
           tag.

        Refused while printing, on a lane loaded to the toolhead, on a lane
        that is not staged, and while the ACE is loading or unloading.

        :param lane_name: the lane to rescan
        :param gcmd: the command, for DIST=/SPEED=, the console and the spool assignment
        """
        dist = gcmd.get_float("DIST", self.RESCAN_DIST_MM, minval=10.0)
        speed = gcmd.get_float("SPEED", float(self.stage_scan_speed), minval=1.0, maxval=140.0)
        try:
            lane, slot = self._rescan_target(lane_name)
            back, dist = self._rescan_room(lane, slot, dist)
            gcmd.respond_info(f"ACE2 RFID: turning {lane_name}'s spool past the reader...")
            tag, seen = self._rescan_run(lane_name, slot, back, dist, speed)
        except StageError as e:
            raise gcmd.error(str(e))
        if not tag:
            gcmd.respond_info(f"ACE2 RFID: no tag read on {lane_name}"
                              f"{'' if seen else ' (none came past the reader)'}"
                              f"; the lane is back where it was")
            return
        uid = tag.get("uid")
        if uid is not None:
            self._slot_uid[slot] = uid
        self.apply_to_lane(lane, tag, gcmd=gcmd)

    def _rescan_target(self, lane_name: str) -> Tuple[Any, int]:
        """
        The lane and slot a rescan or a staged tag write turns.

        :param lane_name: the lane to turn
        :return tuple: (lane, physical slot)
        :raises StageError: with why its spool may not be turned
        """
        ace2 = self.ace2
        slot = self._physical_slot(lane_name)
        if slot is None:
            error_str = f"lane {lane_name!r} has no ACE2 slot (set lane_slot_map)"
            raise StageError(error_str)
        if (self.disable_rfid
            or not self._rfid_enabled(lane_name)):
            error_str = f"ACE2 RFID is off for {lane_name}"
            raise StageError(error_str)
        lane = (getattr(self.afc, "lanes", None) or {}).get(lane_name)
        if lane is None:
            error_str = f"{lane_name} is not an AFC lane"
            raise StageError(error_str)
        if getattr(lane, "tool_loaded", False):
            error_str = (f"{lane_name} is loaded to the toolhead; unload it "
                         f"before its spool is turned past the reader")
            raise StageError(error_str)
        if self._is_printing():
            error_str = "turning the spool past the reader moves filament; not while printing"
            raise StageError(error_str)
        if not getattr(lane, "loaded_to_hub", False):
            error_str = f"{lane_name} is not staged, so there is no filament to turn the spool with"
            raise StageError(error_str)
        conn = getattr(ace2, "_ace", None)
        if (conn is None
            or not getattr(conn, "connected", False)):
            error_str = "ACE serial not connected"
            raise StageError(error_str)
        if getattr(ace2, "_operation_active", False):
            error_str = "the ACE is loading or unloading; try again when it is done"
            raise StageError(error_str)
        return lane, int(slot)

    def _rescan_room(self, lane: Any, slot: int, dist: float) -> Tuple[float, float]:
        """
        Where a rescan starts, and how far it can feed from there.

        With the way to the lane's toolhead free it starts where the lane
        stands. With another filament in it the lane has to wind back first,
        which pulls it out of the slot when too little is staged. What staging
        fed is known, what an unload leaves is not, so only a lane that still
        stands where staging left it winds back.

        :param lane: the lane
        :param slot: its physical slot
        :param dist: how far to feed at the most, mm
        :return tuple: (mm to wind back first, mm to feed)
        :raises StageError: when the lane can move neither way
        """
        hub = lane.hub_obj
        ahead = getattr(hub, "afc_bowden_length", 0.0) - self.RESCAN_MARGIN_MM
        if (ahead >= 10.0
            and not hub.state
            and not lane.extruder_obj.lane_loaded):
            return 0.0, min(dist, ahead)
        if not self._still_staged(lane, slot):
            error_str = (f"{lane.name}'s spool can't be turned past the reader now: the way to "
                         f"its toolhead is taken, and winding it back could pull it out of its "
                         f"slot. Unload the toolhead and scan again")
            raise StageError(error_str)
        staged = self.RESCAN_STAGED_SHARE * (lane.dist_hub + self.ace2.stage_initial_dist)
        dist = min(dist, staged - self.RESCAN_MARGIN_MM)
        if dist < 10.0:
            error_str = (f"{lane.name} has too little filament staged to turn "
                         f"its spool past the reader")
            raise StageError(error_str)
        return dist, dist

    def _still_staged(self, lane: Any, slot: int) -> bool:
        """
        Whether a lane's filament stands where staging left it: AFC has not
        unloaded it since, and the slot's last move was a feed by the unit's
        own count, which outlasts a Klipper restart.

        :param lane: the lane
        :param slot: its physical slot
        :return bool: True when nothing pulled it back since
        """
        counts = self.ace2._settled_counts(slot)
        return (lane.name not in self.ace2._hub_load_suppressed
                and counts is not None
                and counts["decoder"] > 0)

    def _rescan_run(self, lane_name: str, slot: int, back: float, dist: float, speed: float,
                    hold: Optional[Callable[[Callable[[str], bool]], Any]] = None
                    ) -> Tuple[Optional[dict], bool]:
        """
        Turn a lane's spool past the reader, read its tag at rest and put the
        lane back where it was, whatever came of the read.

        With ``hold`` (a staged tag write), the tag at rest only has to answer,
        not decode (a blank tag has nothing to decode), and hold(excluded)
        runs right there, the reader handed over, before the filament goes
        back.

        :param lane_name: the lane, for the log
        :param slot: its physical slot
        :param back: how far to wind back first, mm
        :param dist: how far to feed for the tag at the most, mm
        :param speed: the feed speed past the reader, mm/s
        :param hold: run with the tag at rest in the field
        :return tuple: (the tag read at rest, or None; whether one came to the
            reader)
        :raises StageError: with what failed and where that left the lane
        """
        turn = _SpoolTurn(self.ace2, slot)
        tag = None
        seen = False
        failed: List[str] = []
        with self.ace2._operation():
            self._suppress_assist(range(self.ace2.SLOTS_PER_UNIT))
            try:
                tag, seen = self._turn_and_read(lane_name, slot, turn, dist, speed, back=back,
                                                hold=hold)
            except Exception as e:
                failed.append(str(e))
                self.logger.debug(f"ACE2 RFID: the scan of {lane_name} failed: {e}",
                                  traceback=traceback.format_exc())
            try:
                if turn.pos is not None:
                    turn.go_to(0.0)
            except StageError as e:
                failed.append(str(e))
            finally:
                self._restore_assist()
        if failed:
            error_str = "; ".join(failed + [turn.where()])
            raise StageError(error_str)
        return tag, seen

    def _stage_write_around(self, lane_name: str, slot: int, body: Callable[..., Any]) -> None:
        """
        AFC_RFID_WRITE / AFC_RFID_ENROLL LANE= on an ACE 2 lane: run the
        rescan's motion and write the tag where it comes to rest, then put the
        lane back where it was. Runs on the reactor.

        :param lane_name: the lane whose spool carries the tag
        :param slot: the slot of the reader the write was sent to
        :param body: the write, called with the sibling excluder
        :raises StageError: when the spool must not or cannot be turned
        """
        lane, lane_slot = self._rescan_target(lane_name)
        if lane_slot != slot:
            error_str = (f"{lane_name} is on slot {lane_slot}; write it "
                         f"with READER=ace2:slot{lane_slot}")
            raise StageError(error_str)
        back, dist = self._rescan_room(lane, slot, self.RESCAN_DIST_MM)
        tag, seen = self._rescan_run(lane_name, slot, back, dist, float(self.stage_scan_speed),
                                     hold=body)
        if not tag:
            error_str = (f"no tag on {lane_name} "
                         f"{'came to rest at' if seen else 'came past'} the reader; the lane is "
                         f"back where it was")
            raise StageError(error_str)

    def apply_written_tag(self, lane_name: str, tag: dict, gcmd: AFCGcmd) -> None:
        """
        Give a lane the tag AFC_RFID_WRITE / AFC_RFID_ENROLL just wrote to
        its spool, as a rescan would, and note its UID for the slot.

        :param lane_name: the lane whose spool carries the tag
        :param tag: the written tag, shaped like a read
        :param gcmd: command context the spool assignment is run through
        """
        lane = (getattr(self.afc, "lanes", None) or {}).get(lane_name)
        if lane is None:
            error_str = f"{lane_name} is not an AFC lane"
            raise RuntimeError(error_str)
        slot = self._physical_slot(lane_name)
        if (slot is not None
            and tag.get("uid") is not None):
            self._slot_uid[int(slot)] = tag["uid"]
        self.apply_to_lane(lane, tag, gcmd=gcmd)

    cmd_ACE_RFID_SCAN_help = ("Scan a scanner lane's RFID for a presented tag and stage it as the "
                              "next spool id (LANE=, optional SECONDS=)")
    def cmd_ACE_RFID_SCAN(self, gcmd: "GCodeCommand") -> None:
        """
        Watch a scanner lane for a presented tag and stage it as the next spool id.

        LANE= defaults to the only configured scanner lane. The scan runs behind
        the command and reports to the console; reader glitches are caught so a
        bad scan never shuts Klipper down.

        Usage
        -------
        `ACE_RFID_SCAN [LANE=<name>] [SECONDS=<n>]`

        Example
        -------
        ```
        ACE_RFID_SCAN LANE=scanner1 SECONDS=30
        ```
        """
        lane_name = gcmd.get("LANE", None)
        if lane_name is None:
            if len(self._scanner_lanes) == 1:
                lane_name = next(iter(self._scanner_lanes))
            else:
                error_str = "ACE_RFID_SCAN requires LANE= (no single scanner_lanes lane)"
                raise self.printer.command_error(error_str)
        seconds = gcmd.get_float("SECONDS", self.scan_seconds, minval=1.0, maxval=600.0)
        if self._scan_running:
            error_str = "ACE2 RFID scan: a scan is already running"
            raise self.printer.command_error(error_str)
        gcmd.respond_info(
            f"ACE2 RFID scan: present the tag to {lane_name} (scanning {seconds:.0f}s)...")
        # The command returns now; the scan runs behind it in a reactor callback, where
        # pause() is legal. Holding the g-code queue for the whole scan read as a frozen
        # printer. Results go to the console since there is no command left to answer.
        self._scan_running = True
        self.reactor.register_callback(
            lambda et: self._scan_in_background(lane_name, seconds, gcmd="callback"))

    def _scan_in_background(self, lane_name: str, seconds: float, gcmd: AFCGcmd) -> None:
        """
        Run one scan off the g-code queue and report to the console.

        :param lane_name: the scanner lane to watch
        :param seconds: how long to watch for
        :param gcmd: command context the spool staging is run through
        """
        try:
            self.scan_lane(lane_name, seconds, gcmd=gcmd)
        except Exception as e:
            # A reader glitch must never shut Klipper down, and there is no
            # command left to raise to, so even a command_error is reported.
            self.logger.error("ACE2 RFID scan failed", traceback=traceback.format_exc())
            self.gcode.respond_info(f"ACE2 RFID scan: error: {e}")
        finally:
            self._scan_running = False


def load_config(config: "ConfigWrapper") -> AFC_ACE2_RFID:
    """
    Klipper entry point that builds the ACE2 RFID coordinator when this
    module's config section is loaded from the printer config.

    :param config: Klipper config section for this module
    :return AFC_ACE2_RFID: The configured RFID coordinator object
    """
    return AFC_ACE2_RFID(config)
