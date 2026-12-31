# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Bambu AMS <-> Spoolman.

from __future__ import annotations

import chelper
import queue
import threading
import traceback
from configparser import Error as error
from contextlib import nullcontext
from typing import Any, Callable, Dict, Optional, Set, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from afc_lib.utils import AFCGcmd

# That module imports this one back lazily, so there is no import cycle.
from afc_lib.bambu.ams import BAMBU_BRAND, _split_bambu_material, tag_nozzle_temp

try: from afc_lib.utils import ERROR_STR
except:
    error_str = f"Error when trying to import afc_lib.utils.ERROR_STR\n{traceback.format_exc()}"
    raise error(error_str)

try: from afc_lib.rfid.core import (sync_rfid_to_spoolman,
                                  get_auto_spoolman_create,
                                  match_spool_for_tag, merge_duplicate_spool,
                                  density_for_material,
                                  _spool_uids, _norm_uid, _norm_tray_uid,
                                  _spool_tray_uid, _cached_spoolman_client, report_tag_scan,
                                  bambu_multi_color, bambu_variant_id, _DeferredLog,
                                  SpoolmanLookupError)
except:
    error_str = ERROR_STR.format(import_lib="AFC_RFID", trace=traceback.format_exc())
    raise error(error_str)


def _bambu_spoolman_client(afc: Any) -> Optional[Any]:
    """
    Build the SpoolmanClient the way every AFC reader does.

    :param afc: the AFC printer object
    :return Optional[SpoolmanClient]: the client, or None if Spoolman or moonraker is unavailable
    """
    return None if afc.spoolman is None else _cached_spoolman_client(afc)


# Fields only a decoded Bambu profile fills.
_PROFILE_FIELDS = ("material", "sku", "tray_uid", "temp_min", "temp_max")


def _profile_landed(info: dict) -> bool:
    """
    Whether the tag's Bambu profile decoded, whatever this line holds.

    :param info: the bay's slot record
    :return bool: True when any profile field carries a value
    """
    return any(info.get(key) not in (None, "", 0) for key in _PROFILE_FIELDS)


class _QuietInfo:
    """
    A logger passthrough with ``info()`` demoted to ``debug()``.
    """

    def __init__(self, inner: Any) -> None:
        """
        Wrap a logger.

        :param inner: the logger to pass through
        """
        self._inner = inner

    def __getattr__(self, name: str) -> Any:
        """
        Pass anything but info() straight through.

        :param name: the logger attribute
        :return object: the inner logger's attribute
        """
        return getattr(self._inner, name)

    def info(self, message: str, console_only: bool = False) -> None:
        """
        Log at debug instead of info.

        :param message: the line
        :param console_only: AFC logger flag, which debug() does not have
        """
        self._inner.debug(message)


def _run_spoolman_jobs(jobs: queue.Queue) -> None:
    """
    The Spoolman worker thread: run what is queued, forever.

    :param jobs: the callables to run
    """
    try:
        thread_name = threading.current_thread().name
        chelper.get_ffi()[1].set_thread_name(thread_name.encode("utf-8"))
    except Exception:
        # Klipper's chelper may not have it.
        pass
    while True:
        jobs.get()()


class BambuSpoolman:
    """
    The Spoolman half of one Bambu AMS unit.

    :param unit: the afcBambuAMS this instance serves
    """

    #: One Spoolman worker thread for every unit, class-level so a second unit reuses it.
    _spool_q: Optional[queue.Queue] = None
    #: The longest a measurement's summary waits for the tag's record and its Spoolman spool.
    SUMMARY_WAIT_S = 45.0

    def __init__(self, unit: Any, spoolman: bool = True) -> None:
        """
        Per-unit Spoolman state and helpers for one AFC_BambuAMS unit.

        :param unit: the AFC_BambuAMS unit object
        :param spoolman: False for a measurement-only delegate, which keeps the measurement state
        and never talks to Spoolman
        """
        self._u = unit
        #: False on a measurement-only delegate: nothing reaches Spoolman.
        self.spoolman_on = spoolman
        #: (spool id, tag UID) -> whether Spoolman has other tags on record for that spool.
        self._binding_check: Dict[Tuple[str, str], bool] = {}
        #: slot -> the tag UID its Spoolman binding came from.
        self._bound_uid: Dict[int, str] = {}
        #: slot -> the AMS's own measured remaining percentage (see _adopt_measured_remain).
        self._measured_remain: Dict[int, int] = {}
        #: slot -> what told that measurement from the one before it.
        self._meas_seq_seen: Dict[int, Any] = {}
        #: slot -> the percent as the AMS read it.
        self._summary_read: Dict[int, int] = {}
        #: tag UID -> the lowest percent its reel measured.
        self._remain_floor: Dict[str, int] = {}
        #: slot -> (pct, nominal, spool_id, sent).
        self._bind_owed: Dict[int, Tuple[int, int, Any, bool]] = {}
        #: slot -> (pct, nominal, grams).
        self._convert_owed: Dict[int, Tuple[int, int, int]] = {}
        #: Tag UIDs Spoolman is being asked about.
        self._spoolman_inflight: Set[str] = set()
        #: Bays whose Spoolman bind has not answered yet.
        self._bind_pending: Set[int] = set()
        #: UIDs Spoolman has already said it does not know.
        self._spoolman_no_match: Set[str] = set()
        #: slot -> (pct, grams, nominal, when to stop waiting), the operator summaries held until
        #: the bay's record can answer them.
        self._pending_summary: Dict[int, Tuple[int, int, int, float]] = {}

    def forget_measurement(self, slot: int) -> None:
        """
        Drop a bay's measurement and what it still owes the lane.

        :param slot: 0-based AMS slot index
        """
        for held in (self._measured_remain, self._meas_seq_seen, self._bind_owed,
                     self._convert_owed):
            held.pop(slot, None)

    def forget_spool(self, slot: int) -> None:
        """
        Drop what is held of the spool that left a bay.

        :param slot: 0-based AMS slot index
        """
        self.forget_measurement(slot)
        self._pending_summary.pop(slot, None)
        self._bound_uid.pop(slot, None)
        self.forget_misses()

    def forget_misses(self, uid: Optional[str] = None) -> None:
        """
        Have Spoolman asked again for tags it did not know.

        :param uid: a tag's UID, None for every tag
        """
        self._spoolman_no_match -= {miss for miss in self._spoolman_no_match
                                    if (uid is None
                                        or miss.lower() == uid.lower())}
        # The binding-contradiction memo is kept.

    def _spoolman_slot_info(self, info: dict) -> dict:
        """
        Translate a bridge slot dict into the shape sync_rfid_to_spoolman expects, the one every
        AFC reader builds.

        :param info: normalized bridge slot info
        :return dict: Spoolman-shaped slot_info
        """
        material, sub_type = _split_bambu_material(info.get("material") or "")
        # A black tag's record has no "color" (bridge_color_to_rgb), only "color_black".
        color = info.get("color") or ("000000" if info.get("color_black") else "")
        si = {
            "uid": info.get("rfid_uid") or "",
            "brand": BAMBU_BRAND,
            "material": material or "",
            "sub_type": sub_type or "",
            "color_hex": color or None,
            "diameter": 1.75,
            "extruder_temp": tag_nozzle_temp(info),
            "extruder_temp_min": info.get("temp_min"),
            "extruder_temp_max": info.get("temp_max"),
            "weight_g": info.get("weight") or 1000,
        }
        if info.get("tray_uid"):
            si["tray_uid"] = info["tray_uid"]
        variant = bambu_variant_id(info)
        if variant:
            si["variant_id"] = variant
        sku = (info.get("sku") or "").upper()
        if sku.startswith("GF"):
            si["material_id"] = sku
        # The AMS reports a multi-color spool's first color only.
        entry = bambu_multi_color(si)
        if (entry
            and entry[1]):
            si["multi_color"] = list(entry[1])
        return si

    def _binding_contradicted(self, spool_id: Any, uid: str) -> bool:
        """
        Does Spoolman say the bound spool is NOT the one whose tag is in the bay? Runs on the
        worker thread.

        :param spool_id: the Spoolman id the lane is currently bound to
        :param uid: the tag UID actually present in the bay
        :return bool: True only if Spoolman positively contradicts the binding
        """
        key = (str(spool_id), uid)
        if key not in self._binding_check:
            client = _bambu_spoolman_client(self._u.afc)
            spool = client.get_spool(int(spool_id)) if client is not None else None
            # No answer is no verdict, so it is asked again.
            if not spool:
                return False
            known = _spool_uids(spool)
            # No UIDs recorded => nothing to contradict.
            self._binding_check[key] = (bool(known)
                                        and _norm_uid(uid) not in known)
        return self._binding_check[key]

    def _spoolman_bg(self, job: Callable[[_DeferredLog], None]) -> None:
        """
        Run a job on the Spoolman worker thread all units share. What it logs, and what the
        Spoolman client logs during it, is said on the reactor, the only thread AFC's logger may be
        used on.

        :param job: the HTTP work, called with the log it writes to
        """
        unit = self._u

        def run() -> None:
            """
            The job, then its lines.
            """
            log = _DeferredLog()
            try:
                client = _bambu_spoolman_client(unit.afc)
                with nullcontext() if client is None else client.logging_to(log):
                    job(log)
            except Exception as e:
                log.debug(f"{unit.name}: a Spoolman request failed: {e}",
                          traceback=traceback.format_exc())
            unit.afc.reactor.register_async_callback(lambda _et: log.replay(unit.logger))

        if BambuSpoolman._spool_q is None:
            BambuSpoolman._spool_q = queue.Queue()
            threading.Thread(target=_run_spoolman_jobs, args=(BambuSpoolman._spool_q,),
                             daemon=True, name="afc_bambu_spool").start()
        BambuSpoolman._spool_q.put(run)

    def _bind_by_uid_bg(self, lane: Any, slot: int, uid: str, note: str, tray_uid: str = "",
                        restored: bool = False) -> None:
        """
        Match this tag against Spoolman off-reactor; bind the lane on-reactor.

        :param lane: the AFC lane to bind
        :param slot: 0-based AMS slot index
        :param uid: the tag UID to look up
        :param note: where the read came from, for the log line
        :param tray_uid: the tag's 16-byte roll identity, when it carries one
        :param restored: the unit's lookup for a lane AFC restored with no spool
        (afcBambuAMS._lookup_unbound), not a read of the bay.
        """
        if uid in self._spoolman_inflight:
            return
        self._spoolman_inflight.add(uid)
        self._bind_pending.add(slot)
        self._mark_bind_sent(slot)
        tray_uid = _norm_tray_uid(tray_uid)

        def job(log: _DeferredLog) -> None:
            """
            Worker-thread half: the Spoolman lookups, no Klipper state.

            :param log: takes what is said here
            """
            answered, spool, by_tray = False, None, False
            try:
                answered, spool, by_tray = self._find_spool(lane, uid, tray_uid, restored, log)
            except SpoolmanLookupError:
                # Said when the next try is planned.
                pass
            except Exception:
                log.debug(f"{self._u.name}: Spoolman lookup of {uid.upper()} failed",
                          traceback=traceback.format_exc())

            def apply(eventtime: float) -> None:
                """
                Reactor half: what the worker logged, then the bind.

                :param eventtime: reactor time of this firing (unused)
                """
                log.replay(self._u.logger)
                by = f"tray UID {tray_uid}" if by_tray else f"UID {uid}"
                self._bind_answered(lane, slot, uid, answered, spool, f"by {by}{note}", restored)

            self._u.afc.reactor.register_async_callback(apply)

        self._spoolman_bg(job)

    def _find_spool(self, lane: Any, uid: str, tray_uid: str, restored: bool,
                    log: _DeferredLog) -> Tuple[bool, Optional[dict], bool]:
        """
        Ask Spoolman whose spool a tag is, and bring that spool's record up to date. Runs on the
        worker thread.

        :param lane: the AFC lane the tag was read for
        :param uid: the tag UID
        :param tray_uid: the tag's roll identity, "" for none
        :param restored: not a read of the bay, so Spoolman's browsers are not told
        :param log: takes what is said here
        :return tuple: (whether Spoolman could be asked, the spool or None, whether the roll
        identity matched it)
        """
        client = _bambu_spoolman_client(self._u.afc)
        if client is None:
            return False, None, False
        spool, by_tray, dupe_id = match_spool_for_tag(client, uid, tray_uid)
        if spool is not None:
            if dupe_id is not None:
                # Spoolman holds this reel twice: fold the other record in.
                spool = merge_duplicate_spool(client, spool, dupe_id, tray_uid, log,
                                              self._u.name) or spool
            if (tray_uid
                and not by_tray):
                have = _spool_tray_uid(spool)
                if not have:
                    client.write_tray_uid(spool["id"], tray_uid)
                elif have != tray_uid:
                    log.debug(f"{self._u.name}: spool {spool['id']} carries tray UID {have} but "
                              f"this tag says {tray_uid} -- left alone; one of them is on the "
                              f"wrong record")
            # So the next read matches directly.
            client.write_spool_metadata(spool["id"], uid=uid, tag_format="bambu")
        if not restored:
            # A read of the bay, matched or not: tell Spoolman's paired browsers.
            report_tag_scan(client, lane.name, uid, "bambu")
        return True, spool, by_tray

    def _bind_answered(self, lane: Any, slot: int, uid: str, answered: bool,
                       spool: Optional[dict], how: str, restored: bool) -> None:
        """
        Bind the lane to the spool Spoolman found for its bay's tag.

        :param lane: the AFC lane the lookup was for
        :param slot: 0-based AMS slot index
        :param uid: the tag UID that was looked up
        :param answered: whether Spoolman answered at all
        :param spool: the spool it found, None for none
        :param how: what matched, for the log line
        :param restored: the lookup was for a lane AFC restored with no spool
        """
        self._spoolman_inflight.discard(uid)
        self._u._lookup_retry.pop(slot, None)
        if not answered:
            self._lookup_unanswered(lane, slot, uid)
        elif spool is None:
            self._spoolman_no_match.add(uid)
            # No spool, so no bind: nothing is owed a measurement a later hand-bind should not
            # inherit.
            self._bind_owed.pop(slot, None)
        elif (restored
              and not self._spool_weighed(spool)):
            self._lookup_refuse(lane, slot, uid, spool["id"])
        elif (lane.spool_id in (None, "", 0)
              and not self._tag_left(slot, uid)):
            self._u.logger.debug(f"{self._u.name}: matched {lane.name} to Spoolman spool "
                                 f"{spool['id']} {how}")
            # AFC's set_spoolID binds when its fetch answers (on_done), so the bay's bind stays
            # pending until then.
            self._u.afc.spool.set_spoolID(
                lane, spool["id"],
                on_done=lambda: self._bind_landed(lane, slot, uid, gcmd="callback"),
                gcmd="callback")
            return
        self._bind_pending.discard(slot)
        self._drain_spool_summary(slot)

    def _spool_weighed(self, spool: dict) -> bool:
        """
        Whether AFC will keep a lane linked to this spool.

        :param spool: the matched Spoolman spool
        :return bool: True when a bind will not clear the lane
        """
        return (self._u.afc.spool.disable_weight_check
                or (spool.get("remaining_weight") or 0) > 0)

    def _lookup_unanswered(self, lane: Any, slot: int, uid: str) -> None:
        """
        A lookup that Spoolman did not answer: ask again later (_lookup_waits).

        :param lane: the lane the lookup was for
        :param slot: 0-based AMS slot index
        :param uid: the tag UID that was looked up
        """
        if not self._bay_carries(slot, uid):
            return
        u = self._u
        u._spoolman_latched.discard(slot)
        u._lookup_retry[slot] = u.afc.reactor.monotonic() + u.LOOKUP_RETRY_S
        u.logger.debug(f"{u.name}: Spoolman did not answer the lookup of {uid.upper()} for "
                       f"{lane.name}; asking again in {u.LOOKUP_RETRY_S:.0f} s")

    def _lookup_waits(self, slot: int) -> bool:
        """
        Whether this bay's last lookup went unanswered and is not due again yet.

        :param slot: 0-based AMS slot index
        :return bool: True until the time _lookup_unanswered set
        """
        due = self._u._lookup_retry.get(slot)
        return (due is not None
                and self._u.afc.reactor.monotonic() < due)

    def _lookup_refuse(self, lane: Any, slot: int, uid: str, sid: Any) -> None:
        """
        A restored lane's match that AFC would clear the lane for: not bound.

        :param lane: the lane the lookup was for
        :param slot: 0-based AMS slot index
        :param uid: the tag UID that was looked up
        :param sid: the Spoolman spool id it matched
        """
        if not self._bay_carries(slot, uid):
            return
        self._bind_owed.pop(slot, None)
        u = self._u
        u._lookup_refused[slot] = (uid, sid)
        u.logger.info(f"{u.name}: {lane.name} -- tag {uid.upper()} matches Spoolman spool {sid}, "
                      f"which has no remaining weight on record, so the lane was not linked to it "
                      f"(AFC clears a lane linked to a spool without one). Correct spool {sid}'s "
                      f"weight in Spoolman, then run AFC_BAMBU_SCAN LANE={lane.name} to link it")

    def _bay_carries(self, slot: int, uid: str) -> bool:
        """
        Whether the bay still holds the tag a lookup was sent about.

        :param slot: 0-based AMS slot index
        :param uid: the tag UID the lookup was for
        :return bool: True when the bay's record is present with that UID
        """
        rec = self._u._slots[slot]
        return (bool(rec.get("present"))
                and (rec.get("rfid_uid") or "").lower() == uid.lower())

    def _tag_left(self, slot: int, uid: str) -> bool:
        """
        Whether the tag a bind was made from has left the bay.

        :param slot: 0-based AMS slot index
        :param uid: the tag UID the bind was made from
        :return bool: True when the bay is empty, holds another tag, or was seen emptied and has not
        been read since
        """
        rec = self._u._slots[slot]
        # Nothing heard of the bay on this connection.
        if not rec:
            return False
        if not rec.get("present"):
            return True
        if rec.get("rfid_uid"):
            return rec["rfid_uid"].lower() != uid.lower()
        return slot in self._u._removed_bays

    def _create_landed(self, lane: Any, slot: int, uid: str, *, gcmd: AFCGcmd) -> None:
        """
        A sync that may create its spool has run its course: settle it (_bind_landed). When it
        linked no spool, ask off the reactor whether Spoolman answers at all, as no answer is not
        a miss.

        :param lane: the lane the sync was for
        :param slot: 0-based AMS slot index
        :param uid: the tag UID the sync was made from
        :param gcmd: command context the lane defaults are applied through
        """
        if lane.spool_id not in (None, "", 0):
            self._bind_landed(lane, slot, uid, gcmd=gcmd)
            return
        afc = self._u.afc

        def job(_log: _DeferredLog) -> None:
            """
            Worker-thread half: whether Spoolman answers, no Klipper state.

            :param _log: unused
            """
            client = _bambu_spoolman_client(afc)
            down = (client is None
                    or not client.reachable())
            afc.reactor.register_async_callback(lambda _et: self._bind_landed(
                lane, slot, uid, miss=True, down=down, gcmd="callback"))

        self._spoolman_bg(job)

    def _bind_landed(self, lane: Any, slot: int, uid: str, miss: bool = False, down: bool = False,
                     *, gcmd: AFCGcmd) -> None:
        """
        A bind this module sent has run its course: settle it, then say the summary that was waiting
        on it.

        :param lane: the lane the bind was for
        :param slot: 0-based AMS slot index
        :param uid: the tag UID the bind was made from
        :param miss: record an unbound answer in _spoolman_no_match
        :param down: Spoolman gave no answer, so an unbound lane is looked up again later
        :param gcmd: command context the lane defaults are applied through
        """
        self._bind_pending.discard(slot)
        bound = lane.spool_id not in (None, "", 0)
        if self._tag_left(slot, uid):
            if bound:
                self._drop_late_bind(lane, slot, uid, gcmd)
        elif bound:
            self._bound_uid[slot] = uid
        elif down:
            self._lookup_unanswered(lane, slot, uid)
        else:
            if miss:
                self._spoolman_no_match.add(uid)
            self._bind_owed.pop(slot, None)
        self._drain_spool_summary(slot)

    def _drop_late_bind(self, lane: Any, slot: int, uid: str, gcmd: AFCGcmd) -> None:
        """
        Take a lane's Spoolman link back that landed after its spool had left the bay.

        :param lane: the lane that was linked
        :param slot: 0-based AMS slot index
        :param uid: the tag UID the bind was made from
        :param gcmd: command context the lane defaults are applied through
        """
        u = self._u
        try:
            u._clear_lane_filament(lane)
            u._unbind_spool(lane, f"its Spoolman link for tag {uid.upper()} landed after that "
                                  f"spool left the bay")
            # A reel nothing has read goes back on lane defaults.
            rec = u._slots[slot]
            if (rec.get("present")
                and slot not in u._defaults_due):
                u._defaults_until_read(slot, rec, say=False, gcmd=gcmd)
            u.afc.save_vars()
        except Exception:
            # Raised out of a reactor callback, this would stop Klipper.
            u.logger.debug(f"{u.name}: could not take {lane.name}'s late Spoolman link back",
                           traceback=traceback.format_exc())

    def _surface_released(self, slot: int) -> bool:
        """
        Whether the unit's surface path will dispatch this bay's bind.

        :param slot: 0-based AMS slot index
        :return bool: True when the surface path is not held for this bay
        """
        return (slot in self._u._scanned_bays
                or slot in self._u._cleared_bays)

    def _sync_owed(self, slot: int, info: dict) -> bool:
        """
        Whether this bay's Spoolman bind is still to be dispatched.

        :param slot: 0-based AMS slot index
        :param info: that bay's record from the unit
        :return bool: True while the bind is still to be dispatched
        """
        if (not self.spoolman_on
            or self._u.afc.spoolman is None
            or not info.get("rfid_uid")):
            return False
        if self._surface_released(slot):
            return slot not in self._u._spoolman_latched
        return self._u._lookup_coming(slot, info)

    def _bind_coming(self, slot: int, info: dict) -> bool:
        """
        Whether a Spoolman bind may still attach a spool to this bay's lane.

        :param slot: 0-based AMS slot index
        :param info: that bay's record from the unit
        :return bool: True while a bind for this bay is out or may still be sent
        """
        if (not self.spoolman_on
            or self._u.afc.spoolman is None):
            return False
        if slot in self._bind_pending:
            return True
        if (self._surface_released(slot)
            and slot not in self._u._spoolman_latched
            and (info.get("rfid_uid")
                 or self._u._scan_t0[slot] is not None)):
            return True
        return self._u._lookup_coming(slot, info)

    def _mark_bind_sent(self, slot: int) -> None:
        """
        This module has just dispatched a Spoolman bind for this bay.

        :param slot: 0-based AMS slot index
        """
        if slot in self._bind_owed:
            self._bind_owed[slot] = (*self._bind_owed[slot][:3], True)

    def _spoolman_sync(self, lane: Any, info: dict, restored: bool = False, *,
                       gcmd: AFCGcmd) -> None:
        """
        Bind this bay in Spoolman, then release the summary that was waiting.

        :param lane: the AFC lane
        :param info: normalized bridge slot info (must carry rfid_uid)
        :param restored: the unit's lookup for a lane AFC restored with no spool (see
        _spoolman_sync_inner)
        :param gcmd: the command this runs under, or "callback"
        """
        slot = info["index"]
        if self._lookup_waits(slot):
            # Without its latch the bay is synced again on the next frame, until it is due.
            self._u._spoolman_latched.discard(slot)
            return
        self._spoolman_sync_inner(lane, info, restored=restored, gcmd=gcmd)
        if (slot in self._bind_owed
            and not self._bind_owed[slot][3]):
            self._bind_owed.pop(slot)
        if slot not in self._bind_pending:
            self._drain_spool_summary(slot)

    def _spoolman_sync_inner(self, lane: Any, info: dict, restored: bool = False, *,
                             gcmd: AFCGcmd) -> None:
        """
        Bind this lane's spool to Spoolman by tag UID, creating it if allowed.

        :param lane: the AFC lane
        :param info: normalized bridge slot info (must carry rfid_uid)
        :param restored: the unit's lookup for a restored lane with no spool
        (afcBambuAMS._lookup_unbound), not a read of the bay
        :param gcmd: the command this runs under, or "callback"
        """
        uid = info.get("rfid_uid")
        # An empty bay has no tag to bind.
        if (not uid
            or not info.get("present")):
            return
        slot = info["index"]
        if lane.spool_id not in (None, "", 0):
            prev = self._bound_uid.get(slot)
            if prev == uid:
                return
            if prev is None:
                # The memo does not survive a restart but the binding does, so Spoolman is asked
                # whether the bound spool is this reel.
                self._check_bound(lane, info, restored)
                return
            # A different tag is in the bay, so the binding names the previous spool.
            self._u._unbind_spool(lane, f"tag {uid.upper()} is in this bay now, not "
                                        f"{prev.upper()}")
        afc = self._u.afc
        # A UID Spoolman does not know is remembered, not retried.
        if (afc.spoolman is None
            or uid in self._spoolman_no_match):
            return
        si = self._spoolman_slot_info(info)
        if (si["material"]
            and not restored
            and get_auto_spoolman_create(lane, self._u.auto_spoolman_create)):
            self._bind_pending.add(slot)
            self._mark_bind_sent(slot)
            sync_rfid_to_spoolman(
                afc, lane, si, _QuietInfo(self._u.logger), "Bambu RFID", allow_create=True,
                reactor=afc.reactor,
                on_done=lambda: self._create_landed(lane, slot, uid, gcmd=gcmd), gcmd=gcmd)
        else:
            self._bind_by_uid_bg(lane, slot, uid,
                                 "" if si["material"] else " (no tag profile decoded)",
                                 tray_uid=info.get("tray_uid") or "", restored=restored)

    def _check_bound(self, lane: Any, info: Dict[str, Any], restored: bool) -> None:
        """
        Have Spoolman asked, off the reactor, whether the spool a lane is linked to is the reel in
        its bay. When it is another one, the link is dropped and the reel synced without it.

        :param lane: the AFC lane, linked to a spool this module did not bind from the bay's tag
        :param info: normalized bridge slot info (must carry rfid_uid)
        :param restored: how the reel is synced, as for _spoolman_sync
        """
        uid, slot, bound = info["rfid_uid"], info["index"], lane.spool_id

        def answered(why: Optional[str], gcmd: AFCGcmd) -> None:
            """
            Reactor half: keep the link, or replace it.

            :param why: what Spoolman records that shows another reel, None when nothing does
            :param gcmd: command context the reel's own bind runs through
            """
            self._bind_pending.discard(slot)
            if (why
                and str(lane.spool_id) == str(bound)
                and self._bay_carries(slot, uid)):
                self._u._unbind_spool(lane, f"tag {uid.upper()} is in this bay now, and {why}")
                self._u.afc.save_vars()
                self._spoolman_sync(lane, info, restored=restored, gcmd=gcmd)
            else:
                self._drain_spool_summary(slot)

        if self._u._check_kept_link(lane, info, answered):
            # Held like a bind, so the measurement and the summary wait for the answer.
            self._bind_pending.add(slot)
            self._mark_bind_sent(slot)

    def _apply_remain_weight(self, lane: Any, slot: int) -> None:
        """
        Finish what a measurement still owes this bay, once.

        :param lane: the AFC lane
        :param slot: 0-based AMS slot index
        """
        # Extrusion owns the weight from here, and a spool that has been fed no longer holds what
        # was measured.
        if lane.tool_loaded:
            self._bind_owed.pop(slot, None)
            self._convert_owed.pop(slot, None)
            return
        if slot in self._bind_owed:
            self._settle_bind_owed(lane, slot)
        if slot in self._convert_owed:
            self._settle_convert_owed(lane, slot)

    def _settle_bind_owed(self, lane: Any, slot: int) -> None:
        """
        Hand a measurement to the spool this bay's bind attached after it.

        :param lane: the AFC lane
        :param slot: 0-based AMS slot index, in _bind_owed
        """
        pct, nominal, prior, sent = self._bind_owed[slot]
        u, sid = self._u, lane.spool_id
        if sid in (None, "", 0):
            if (not self.spoolman_on
                or u.afc.spoolman is None):
                self._bind_owed.pop(slot)
            return
        if sid == prior:
            # The spool the adoption wrote.
            if (sent
                and slot not in self._bind_pending):
                self._bind_owed.pop(slot)
            return
        self._bind_owed.pop(slot)
        if not sent:
            return
        grams = self._grams_for(slot, lane, pct, nominal)
        # The lane takes it either way.
        lane.weight = grams
        self._requote_summary(slot, grams)
        u.logger.debug(f"{u.name}: {lane.name} bound to spool {sid} after its measurement; "
                       f"handing the measured {grams} g to it")
        self._push_measured_to_spoolman(lane, grams, pct, nominal)
        # Grams made without a density are still owed their material, against the figure just
        # written.
        if slot in self._convert_owed:
            if self._density_of(slot, lane) is not None:
                self._convert_owed.pop(slot)
            else:
                self._convert_owed[slot] = (pct, nominal, grams)
        u.afc.save_vars()

    def _settle_convert_owed(self, lane: Any, slot: int) -> None:
        """
        Weigh a measurement at its density once the bay's material is known.

        :param lane: the AFC lane
        :param slot: 0-based AMS slot index, in _convert_owed
        """
        pct, nominal, written = self._convert_owed[slot]
        if int(lane.weight or 0) != written:
            self._convert_owed.pop(slot)
            return
        if self._density_of(slot, lane) is None:
            return
        self._convert_owed.pop(slot)
        grams = self._grams_for(slot, lane, pct, nominal)
        if grams == written:
            return
        lane.weight = grams
        self._u.logger.debug(f"{self._u.name}: {lane.name} -- {pct}% weighed at its material now "
                             f"it is known: {grams} g, not the {written} g written before the tag "
                             f"landed")
        self._push_measured_to_spoolman(lane, grams, pct, nominal)
        self._requote_summary(slot, grams)
        self._u.afc.save_vars()

    def _push_measured_to_spoolman(self, lane: Any, grams: int, pct: int, nominal: int) -> None:
        """
        Write a measured weight to the lane's Spoolman spool.

        :param lane: the AFC lane
        :param grams: remaining net weight, grams
        :param pct: the measured percent, for the log when grams were capped
        :param nominal: the spool's full weight in grams, for the same log
        """
        # The one HTTP path in the whole measurement closure, so the one place a measurement-only
        # delegate has to stop.
        if (not self.spoolman_on
            or not self._u.sync_measured_to_spoolman
            or lane.spool_id in (None, "", 0)):
            return
        client = _bambu_spoolman_client(self._u.afc)
        if client is None:
            return
        sid, name = lane.spool_id, self._u.name

        def job(log: _DeferredLog) -> None:
            """
            Worker-thread half: the one Spoolman weight write.

            :param log: takes what is said here
            """
            if client.set_remaining_weight(sid, grams) is None:
                log.debug(f"{name}: Spoolman did not take {grams} g for spool {sid}: no answer, "
                          f"no such spool, or no full weight on record for it")
                return
            capped = ""
            if (pct > 100
                and grams == nominal):
                capped = f" -- measured {pct}%, capped to the spool's {nominal} g nominal"
            log.debug(f"{name}: wrote {grams} g remaining to Spoolman spool {sid} (physical AMS "
                      f"measurement){capped}")

        self._spoolman_bg(job)

    def _queue_spool_summary(self, slot: int, pct: int, grams: int, nominal: int) -> None:
        """
        Hold the operator's summary until the bay's record can answer it.

        :param slot: 0-based AMS slot index
        :param pct: measured remaining percent, RAW (may exceed 100)
        :param grams: remaining weight in grams, already capped
        :param nominal: the spool's full weight in grams
        """
        # A miss judges one lookup, not the UID forever.
        uid = self._u._slots[slot].get("rfid_uid")
        if (uid
            and slot not in self._u._spoolman_latched):
            self.forget_misses(uid)
        deadline = self._u.afc.reactor.monotonic() + self.SUMMARY_WAIT_S
        self._pending_summary[slot] = (pct, grams, nominal, deadline)
        self._drain_spool_summary(slot)

    def _requote_summary(self, slot: int, grams: int) -> None:
        """
        Have a held summary quote the grams its lane was given since.

        :param slot: 0-based AMS slot index
        :param grams: the lane's weight now
        """
        if slot in self._pending_summary:
            pct, _grams, nominal, deadline = self._pending_summary[slot]
            self._pending_summary[slot] = (pct, grams, nominal, deadline)

    def _drain_spool_summary(self, slot: int) -> None:
        """
        Say a held summary once the bay's record can answer it, or give up.

        :param slot: 0-based AMS slot index
        """
        if slot not in self._pending_summary:
            return
        deadline = self._pending_summary[slot][3]
        settled = self._summary_settled(slot)
        if (not settled
            and self._u.afc.reactor.monotonic() < deadline):
            return
        lane = self._u._lane_for_slot(slot)
        if lane is not None:
            # What is owed first, so the line quotes the lane's final grams.
            self._apply_remain_weight(lane, slot)
        pct, grams, nominal, _deadline = self._pending_summary.pop(slot)
        self._say_spool_summary(slot, lane, pct, grams, nominal, settled)

    def _summary_settled(self, slot: int) -> bool:
        """
        Whether a bay's record and its Spoolman lookup can say what a summary tells.

        :param slot: 0-based AMS slot index
        :return bool: False while the tag or Spoolman's answer is still to come
        """
        info = self._u._slots[slot]
        # On an HT the UID arrives well before the profile, so a bare UID settles nothing while the
        # scan is open.
        if (not info.get("material")
            and (not info.get("rfid_uid")
                 or self._u._scan_verdict(slot) == "waiting")):
            return False
        return not self._lookup_out(slot, info)

    def _lookup_out(self, slot: int, info: dict) -> bool:
        """
        Whether this bay's Spoolman lookup is still to be sent or answered.

        :param slot: 0-based AMS slot index
        :param info: that bay's record from the unit
        :return bool: True until Spoolman's answer is on the lane
        """
        uid = (info.get("rfid_uid") or "").lower()
        return (uid in {asked.lower() for asked in self._spoolman_inflight}
                or slot in self._bind_pending
                or self._sync_owed(slot, info))

    def _lookup_open(self, slot: int, info: dict) -> bool:
        """
        Whether this bay's Spoolman lookup is out, owed, to be asked again, or sent with a
        measurement held for it and not bound yet: anything the summary may not answer for yet.

        :param slot: 0-based AMS slot index
        :param info: that bay's record from the unit
        :return bool: True when an answer is still to come
        """
        return (self._lookup_out(slot, info)
                # A retry counts only while the unit will still send it.
                or (slot in self._u._lookup_retry
                    and self._u._lookup_coming(slot, info))
                # A bind this module sent that has not bound the lane yet.
                or (slot in self._bind_owed
                    and self._bind_owed[slot][3]))

    def _lookup_refused_for(self, slot: int, uid: str) -> Any:
        """
        The spool a restored lane's lookup matched and would not bind for want of a remaining
        weight, if that is this tag's answer.

        :param slot: 0-based AMS slot index
        :param uid: the bay's tag UID
        :return Any: the Spoolman spool id, or None
        """
        refused_uid, sid = self._u._lookup_refused.get(slot, ("", None))
        return sid if refused_uid.lower() == uid.lower() else None

    def _say_spool_summary(self, slot: int, lane: Any, pct: int, grams: int, nominal: int,
                           settled: bool = True) -> None:
        """
        One plain-English line for the operator when a spool is measured.

        :param slot: 0-based AMS slot index
        :param lane: the AFC lane, or None
        :param pct: measured remaining percent, RAW (may exceed 100)
        :param grams: remaining weight in grams, already capped
        :param nominal: the spool's full weight in grams
        :param settled: False when the backstop fired before the tag's profile arrived, so a missing
        profile is not called a decode failure
        """
        info = self._u._slots[slot]
        where = lane.name if lane is not None else f"bay {slot}"
        # A reading held down by _remain_floor_pct says so, or the figure looks stuck beside a
        # higher narrated percent.
        read_pct = self._summary_read.get(slot, pct)
        held = (f" (the AMS read {read_pct}% this time against {pct}% before it; filament does "
                f"not grow, so the lower reading stands)" if read_pct > pct else "")
        if pct > 100:
            # Over 100% is a spool larger than the reference full radius (the percent is a volume
            # ratio), not extra filament.
            why = held or (f" (the AMS read {pct}%, meaning it measures a little larger than a "
                           f"reference full spool)")
            amount = f"full -- roughly {grams} g of a {nominal} g spool{why}"
        else:
            amount = f"about {pct}% left -- roughly {grams} g of a {nominal} g spool{held}"
        line = (f"{self._u.name} {where}: {self._tag_words(info, settled)}. Measured {amount}; "
                f"{self._spoolman_words(slot, lane, info, where)}.")
        if self._u.logger.print_debug_console:
            self._u.logger.info(line)
            return
        self._u.logger.debug(line)
        color = f" ({info['color']})" if info.get("color") else ""
        what = f"{info['material']}{color}" if info.get("material") else "no tag"
        left = f"full ({grams} g)" if pct > 100 else f"about {pct}% left ({grams} g)"
        self._u.logger.info(f"{self._u.name} {where}: {what}, {left}")

    def _tag_words(self, info: dict, settled: bool) -> str:
        """
        What a measured bay's tag said, for the operator line.

        :param info: that bay's record from the unit
        :param settled: False when the line did not wait for the tag's profile any longer
        :return str: the words
        """
        uid, material = (info.get("rfid_uid") or "").upper(), info.get("material")
        if material:
            # "tag read" is a claim about this scan.
            read = "tag read" if info.get("scan_res") in (None, 1) else "tag on file"
            color = f" ({info['color']})" if info.get("color") else ""
            return f"{read}: {material}{color}" + (f" [tag {uid}]" if uid else "")
        if not uid:
            return "no tag on this spool"
        if not settled:
            return (f"tag {uid} -- the profile had not arrived yet when this was reported, so the "
                    f"material is not in this line. It lands on the lane by itself a moment "
                    f"later; nothing needs doing")
        if _profile_landed(info):
            return f"tag {uid} read" + (f": {info['sku']}" if info.get("sku") else "")
        # The advice only holds with the Spoolman module on.
        return (f"tag {uid} read but its profile could not be decoded (not a Bambu tag?)"
                + (" -- bind that UID to a spool in Spoolman and it will match from now on"
                   if self.spoolman_on else ""))

    def _spoolman_words(self, slot: int, lane: Any, info: dict, where: str) -> str:
        """
        Where a measurement went, for the operator line.

        :param slot: 0-based AMS slot index
        :param lane: the AFC lane, or None
        :param info: that bay's record from the unit
        :param where: how the line names the bay
        :return str: the words
        """
        sid = lane.spool_id if lane is not None else None
        uid = info.get("rfid_uid") or ""
        tag = uid.upper()
        if not self.spoolman_on:
            # No claim about Spoolman: nothing here talked to it.
            return ("kept on the lane -- RFID is off (no rfid: True on its chain)"
                    + (f", so Spoolman spool {sid} was not updated"
                       if sid not in (None, "", 0) else ""))
        if not self._u.sync_measured_to_spoolman:
            return "Spoolman sync is off, so this is kept on the lane only"
        if sid not in (None, "", 0):
            # A spool that was fed before its link landed keeps the weight Spoolman has.
            return f"{'linked' if lane.tool_loaded else 'sent'} to Spoolman spool {sid}"
        # The "not linked" prefix is a claim, so only branches that established it use it.
        unlinked = "not linked to a Spoolman spool, so this is kept on the lane only"
        if not uid:
            return unlinked
        if self._lookup_open(slot, info):
            return (f"a Spoolman lookup for {tag} is in progress; the measurement "
                    + ("goes to the spool it finds" if slot in self._bind_owed
                       else "is on the lane for now"))
        if not info.get("material"):
            return f"{unlinked} -- bind {tag} to a spool in Spoolman to track this reel"
        if uid.lower() in {miss.lower() for miss in self._spoolman_no_match}:
            # Asked and answered: _spoolman_no_match is written only when a lookup came back empty.
            return (f"{unlinked} -- Spoolman has no spool carrying {tag}"
                    + ("" if self._u.auto_spoolman_create else
                       " and auto-create is off for this unit: add 'auto_spoolman_create: True' to "
                       "its [AFC_BridgeBox] section, or bind that UID to an existing spool"))
        refused = self._lookup_refused_for(slot, uid)
        if refused is not None:
            # Asked, matched, and not bound.
            return (f"{unlinked} -- {tag} matches Spoolman spool {refused}, which has no remaining "
                    f"weight on record; correct spool {refused}'s weight in Spoolman, then run "
                    f"AFC_BAMBU_SCAN LANE={where} to link it")
        if slot in self._u._spoolman_latched:
            # The lookup went out on this connection and nothing it found is on the lane now (the
            # link was cleared since, say).
            return (f"{tag} was looked up in Spoolman on this connection and no spool is linked to "
                    f"the lane from it, so the measurement stays on the lane only -- run "
                    f"AFC_BAMBU_SCAN LANE={where} to look it up again")
        return (f"no Spoolman lookup has been made for {tag}, so the measurement stays on the lane "
                f"only -- run AFC_BAMBU_SCAN LANE={where} to link it")

    #: Volume of filament at the unit's own 100% reference, in cm3.
    CAP_REF_VOLUME_CM3 = 663.0

    #: The AMS's reference geometry.
    CAP_HUB_MM = 47.5
    CAP_FULL_MM = 82.6

    @staticmethod
    def _material_key(lane: Any, info: dict) -> str:
        """
        The most SPECIFIC name for what is on the reel, for a density lookup.

        :param lane: the AFC lane (may be None)
        :param info: the bay's normalized slot info
        :return str: the material with its variant, such as "PLA Basic"
        """
        full = info.get("material") or ""
        if (lane is None
            or len(full.split()) > 1):
            return full
        base, sub = lane.material or full, lane.sub_type or ""
        # "PLA Basic" and "PLA" look up the same.
        return base if sub.lower() in base.lower() else f"{base} {sub}".strip()

    def _density_of(self, slot: int, lane: Any) -> Optional[float]:
        """
        The density the capacity model weighs this bay's filament at: its Spoolman filament's, or
        else its material's.

        :param slot: 0-based AMS slot index
        :param lane: the AFC lane (may be None)
        :return Optional[float]: g/cm3, or None when unknown
        """
        # A lane without a spool holds AFC's default density.
        if (lane is not None
            and lane.spool_id not in (None, "", 0)
            and lane.filament_density):
            return lane.filament_density
        material = self._material_key(lane, self._u._slots[slot])
        return density_for_material(material) if material else None

    def _grams_for(self, slot: int, lane: Any, pct: int, nominal: int) -> int:
        """
        Turn a measurement into grams: MASS, not the percent read as a mass.

        :param slot: 0-based AMS slot index
        :param lane: the AFC lane (its Spoolman density wins over the table)
        :param pct: the RAW measured percent, uncapped
        :param nominal: the tag's declared full weight in grams
        :return int: grams to write, at least 1
        """
        density = self._density_of(slot, lane)
        if density is None:
            return max(1, nominal * min(pct, 100) // 100)
        # The radius is finer than the rounded percent.
        full_pct: float = pct
        rec = self._narrated_measure(pct)
        r_mm = (rec["save_radius_m"] or 0) * 1000.0 if rec is not None else 0
        if r_mm > self.CAP_HUB_MM:
            hub2 = self.CAP_HUB_MM ** 2
            full_pct = 100.0 * (r_mm ** 2 - hub2) / (self.CAP_FULL_MM ** 2 - hub2)
        grams = round(density * self.CAP_REF_VOLUME_CM3 * full_pct / 100.0)
        return max(1, min(grams, nominal))

    def _narrated_measure(self, pct: int) -> Optional[dict]:
        """
        The unit's last narrated measurement, when it is the one a percent came from.

        :param pct: the RAW measured percent
        :return Optional[dict]: the bridge's record of it, or None
        """
        if self._u._bridge is None:
            return None
        rec = self._u._bridge.last_cap_measure(self._u.dry_dev_addr)
        return rec if (rec is not None
                       and rec["pct_raw"] == pct) else None

    def _pct_for(self, slot: int, lane: Any, grams: float, nominal: int) -> float:
        """
        The inverse of _grams_for: the percent a lane's grams stand for.

        :param slot: 0-based AMS slot index
        :param lane: the AFC lane (its Spoolman density wins over the table)
        :param grams: the lane's remaining grams
        :param nominal: the tag's declared full weight in grams, above 0
        :return float: the percent, unrounded and uncapped
        """
        density = self._density_of(slot, lane)
        return grams * 100.0 / (nominal if density is None else density * self.CAP_REF_VOLUME_CM3)

    def _log_capacity_sample(self, slot: int, lane: Any, pct: int, grams: int, nominal: int,
                             source: str) -> None:
        """
        Record one capacity measurement, raw, for fitting grams from radius.

        :param slot: 0-based AMS slot index
        :param lane: the AFC lane, for density/spool identity (may be None)
        :param pct: the RAW measured percent, uncapped
        :param grams: the grams actually written, i.e. after the 100% cap
        :param nominal: the tag's declared full weight in grams
        :param source: what produced the measurement, as _adopt_measured_remain names it; a live
        capscan and the firmware's own stamp of a cycle the narration missed are different rows, and
        a fit should be able to tell them apart
        """
        info = self._u._slots[slot]
        density = self._density_of(slot, lane)
        # A radius counts only when its own percent is this measurement's: the live line's, the
        # only one with the circumference, or else the firmware's stamp, which survives a restart.
        radius_m = circ_m = save_r = None
        radius_src = "none"
        rec = self._narrated_measure(pct)
        if rec is not None:
            radius_m, circ_m, save_r = (rec["radius_m"], rec["circumference_m"],
                                        rec["save_radius_m"])
            radius_src = "narration"
        elif (info.get("meas_radius_mm")
              and info.get("meas_pct") == pct):
            radius_m, radius_src = info["meas_radius_mm"] / 1000.0, "slotrec"
        modelled = (f"{density * self.CAP_REF_VOLUME_CM3 * pct / 100.0:.0f}"
                    if density is not None else None)
        self._u.logger.debug(f"capsample unit={self._u.name} slot={slot} "
                             f"lane={lane.name if lane is not None else '?'} "
                             f"spool={lane.spool_id if lane is not None else None} "
                             f"material={self._material_key(lane, info)!r} density={density} "
                             f"pct_raw={pct} radius_m={radius_m} circ_m={circ_m} "
                             f"save_r_m={save_r} radius_src={radius_src} source={source!r} "
                             f"nominal={nominal} grams_written={grams} grams_modelled={modelled}")

    def _remain_floor_pct(self, uid: str, pct: int) -> int:
        """
        The lowest remain% this reel has measured, which is the honest one.

        :param uid: the tag's chip UID, the reel's identity, "" for none
        :param pct: the percent just measured, RAW
        :return int: the percent to report and store this reading as
        """
        return min(pct, self._remain_floor.get(uid.lower(), pct))

    def _adopt_measured_remain(self, slot: int, pct: int, source: str, seq: Any) -> bool:
        """
        Record a physical spool measurement: slot remain%, lane grams, Spoolman.

        :param slot: slot index the measurement belongs to
        :param pct: remaining percent, RAW (may legitimately exceed 100)
        :param source: what produced it, for the log line
        :param seq: what tells this measurement from the one before it
        :return bool: True if the measurement was accepted
        """
        # Sanity range.
        if not 0 < pct <= 200:
            return False
        if self._meas_seq_seen.get(slot) == seq:
            return True
        self._meas_seq_seen[slot] = seq
        # Same number under a new sequence is the other path catching up, not a new measurement.
        if self._measured_remain.get(slot) == pct:
            return True
        # The raw readings, for the next one and the operator line.
        self._measured_remain[slot] = self._summary_read[slot] = pct
        info = self._u._slots[slot]
        nominal, uid = info.get("weight") or 1000, info.get("rfid_uid") or ""
        read, pct = pct, self._remain_floor_pct(uid, pct)
        if uid:
            self._remain_floor[uid.lower()] = pct
        if pct != read:
            self._u.logger.debug(f"{self._u.name}: slot {slot} measured {read}%, held at the "
                                 f"{pct}% this reel measured before -- filament does not grow, "
                                 f"and the odometer is worth about +/-3%")
        lane = self._u._lane_for_slot(slot)
        # Grams are capped at the tag's nominal weight.
        grams = self._grams_for(slot, lane, pct, nominal)
        self._log_capacity_sample(slot, lane, pct, grams, nominal, source)
        if lane is not None:
            lane.weight = grams
        self._queue_spool_summary(slot, pct, grams, nominal)
        self._bind_owed.pop(slot, None)
        self._convert_owed.pop(slot, None)
        if lane is not None:
            self._push_measured_to_spoolman(lane, grams, pct, nominal)
            # Owed to a bind that has not landed.
            if self._bind_coming(slot, info):
                self._bind_owed[slot] = (pct, nominal, lane.spool_id or None,
                                         slot in self._bind_pending)
            # Owed its material.
            if self._density_of(slot, lane) is None:
                self._convert_owed[slot] = (pct, nominal, grams)
        # An unbound lane has no Spoolman re-hydration, so without this the measurement would not
        # survive a restart.
        self._u.afc.save_vars()
        return True


class AFC_BambuAMS_RFID:
    """
    The ``AFC_BambuAMS_rfid`` printer object: the Spoolman half of every Bambu unit with
    ``rfid: True`` (written on its [AFC_BridgeBox] chain), made by the first such unit.

    :param printer: the Klipper printer
    """

    def __init__(self, printer: Any) -> None:
        """
        Per-unit helpers attach lazily.

        :param printer: the Klipper printer
        """
        self.printer = printer
        self.name = "AFC_BambuAMS_rfid"
        #: Names of the units that have asked for a delegate, so the status shows what is actually
        #: wired rather than just "configured".
        self._units: Set[str] = set()

    def get_status(self, eventtime: Optional[float] = None) -> dict:
        """
        Status for the API, and the only way to SEE this object.

        :param eventtime: reactor time (unused)
        :return dict: the units currently delegating to us
        """
        return {"units": sorted(self._units)}

    def for_unit(self, unit: Any) -> BambuSpoolman:
        """
        Build the Spoolman delegate for one AMS unit.

        :param unit: the afcBambuAMS asking for its delegate
        :return BambuSpoolman: the delegate the unit's shims call through
        """
        self._units.add(unit.name)
        return BambuSpoolman(unit)


def measurement_only(unit: Any) -> BambuSpoolman:
    """
    The delegate for a unit that no Spoolman section serves.

    :param unit: the afcBambuAMS it serves
    :return BambuSpoolman: the measurement-only delegate
    """
    return BambuSpoolman(unit, spoolman=False)


def attach(unit: Any, config: "ConfigWrapper") -> AFC_BambuAMS_RFID:
    """
    Turn RFID on for a Bambu unit whose section says ``rfid: True``: the first such unit makes
    the shared ``AFC_BambuAMS_rfid`` object, and every unit's Spoolman shims find it there.

    :param unit: the afcBambuAMS being configured
    :param config: the unit's section (the Bambu half reads no rfid_ options)
    :return AFC_BambuAMS_RFID: the shared object
    """
    printer = config.get_printer()
    shared = printer.lookup_object("AFC_BambuAMS_rfid", None)
    if shared is None:
        shared = AFC_BambuAMS_RFID(printer)
        printer.add_object("AFC_BambuAMS_rfid", shared)
    return shared
