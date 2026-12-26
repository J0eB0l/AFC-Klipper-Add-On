# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Common RFID code for AFC.


from __future__ import annotations
import json
import re
import socket
import threading
import time
import traceback
from contextlib import contextmanager
from typing import (Any, Callable, Dict, Iterator, List, Optional, Set, Tuple, Union,
                    TYPE_CHECKING)
from urllib.request import Request
from urllib.parse import urljoin, quote

if TYPE_CHECKING:
    from klippy import Printer
    from extras.AFC_utils import AFCGcmd
    from extras.AFC_lane import AFCLane


def log_fault(logger: Any, message: str) -> None:
    """
    Log an error the caller goes on after: a warning, and the same line with its traceback in
    AFC.log. Called in the except block.

    :param logger: AFC's logger, or a _DeferredLog off the reactor
    :param message: the line
    """
    logger.warning(message)
    logger.debug(message, traceback=traceback.format_exc())


class SpoolmanLookupError(Exception):
    """
    Spoolman did not answer a lookup, which says nothing about what it holds.
    """


class SpoolmanClient:
    """
    Spoolman write-client for the RFID sync path.
    """

    def __init__(self, moonraker: Any) -> None:
        """
        Wrap a live moonraker object to add the Spoolman write API.

        :param moonraker: AFC moonraker object whose host and GET plumbing (``_get_results``,
        ``get_spool``) are reused
        """
        self._mr = moonraker
        self.host = moonraker.host
        self.logger = moonraker.logger
        # Extra fields Spoolman is known to have, as (kind, key).
        self._known_fields: Set[Tuple[str, str]] = set()
        # Spools scanned for the next load, so only the newest scan sets it.
        self.next_spool_scans = 0
        # Whether this Spoolman links tags natively (0.27+).
        self.native_tags: Optional[bool] = None
        # Whether this Spoolman can search its SpoolmanDB copy (0.26+).
        self.external_search: Optional[bool] = None
        self._version_asked_at: Optional[float] = None
        self._last_scans: Dict[str, Tuple[str, float]] = {}
        # SpoolmanDB search answers by query; the list changes only when Spoolman resyncs it.
        self._external_cache: Dict[str, list] = {}
        self._external_failed_at: Optional[float] = None
        self._thread_log = threading.local()

    @contextmanager
    def logging_to(self, logger: Any) -> Iterator[None]:
        """
        Send this thread's failed-request lines to ``logger`` for the block.

        :param logger: logger-shaped sink, e.g. a _DeferredLog
        :return Iterator[None]: context manager; the previous target is restored on exit
        """
        prev = getattr(self._thread_log, "logger", None)
        self._thread_log.logger = logger
        try:
            yield
        finally:
            self._thread_log.logger = prev

    def _get_results(self, url_string: Union[str, Request], print_error: bool = True) -> Any:
        """
        Delegate a GET/request to the wrapped moonraker's HTTP plumbing.

        :param url_string: URL string or ``urllib`` Request to fetch
        :param print_error: Whether moonraker should log on failure
        :return Any: Parsed result, or None on failure
        """
        return self._mr._get_results(url_string, print_error)

    def _spoolman_proxy(self, method: str, path: str, body: Optional[Any] = None,
                        print_error: bool = True, log_failure: bool = True) -> Any:
        """
        Spoolman API call via moonraker's proxy endpoint.

        :param method: HTTP method, such as GET
        :param path: Spoolman API path, such as /v1/spool
        :param body: Optional request body; a JSON string is decoded to an object so moonraker's
        proxy sets the JSON Content-Type
        :param print_error: Whether to log on a failed request
        :param log_failure: Whether a failed write logs its request body
        :return Any: Parsed JSON result, or None on failure
        """
        payload = {"request_method": method, "path": path}
        if body is not None:
            # Moonraker's proxy needs body as a JSON object so it sets Content-Type.
            if isinstance(body, str):
                try:
                    body = json.loads(body)
                except (ValueError, TypeError):
                    pass
            payload["body"] = body
        url = urljoin(self.host, 'server/spoolman/proxy')
        req = Request(url, json.dumps(payload).encode('utf-8'),
                      headers={"Content-Type": "application/json"})
        result = self._get_results(req, print_error)
        if (result is None
            and method != "GET"
            and log_failure):
            self._log().error(f"Spoolman {method} {path} failed; request body: "
                              f"{json.dumps(body) if body is not None else '(none)'}")
        return result

    def reachable(self) -> bool:
        """
        Return True if the Spoolman server answers a lightweight request.

        :return bool: True when Spoolman answered
        """
        self._version_asked_at = time.monotonic()
        info = self._spoolman_proxy("GET", "/v1/info", print_error=False)
        if info is None:
            return False
        self._learn_native_from_info(info)
        return True

    #: The first Spoolman release that links tags to spools natively.
    NATIVE_TAGS_VERSION = (0, 27)

    #: The first Spoolman release that searches its SpoolmanDB copy.
    EXTERNAL_SEARCH_VERSION = (0, 26)

    #: How long a failed SpoolmanDB search waits before it is asked again.
    EXTERNAL_RETRY_S = 600.0

    def _learn_native_from_info(self, info: Any) -> None:
        """
        Note whether Spoolman links tags natively, from the version its info reports.

        A spool record says it more surely, so the version only fills in an unknown.

        :param info: Spoolman's /v1/info answer
        """
        if not isinstance(info, dict):
            return
        version = _version_tuple(info.get("version"))
        if version is None:
            return
        self.external_search = version >= self.EXTERNAL_SEARCH_VERSION
        if self.native_tags is None:
            self.native_tags = version >= self.NATIVE_TAGS_VERSION

    #: How long an unanswered version question waits before it is asked again.
    VERSION_RETRY_S = 60.0

    def has_native_tags(self) -> bool:
        """
        Whether this Spoolman links tags natively, asking its version when no record has said yet
        (an empty Spoolman has no spool record to learn it from).

        :return bool: True when tags can be linked natively
        """
        if self.native_tags is None:
            now = time.monotonic()
            if (self._version_asked_at is None
                or now - self._version_asked_at >= self.VERSION_RETRY_S):
                self.reachable()
        return bool(self.native_tags)

    def _lookup(self, path: str, what: str) -> list:
        """
        Ask Spoolman for a list, raising SpoolmanLookupError when it does not answer with one.

        :param path: Spoolman API path of the list
        :param what: what is asked for, to name in the error
        :return list: the records, empty when none match
        """
        resp = self._spoolman_proxy("GET", path, print_error=False)
        if not isinstance(resp, list):
            error_str = f"Spoolman did not send its {what}"
            raise SpoolmanLookupError(error_str)
        return resp

    def search_spools(self, filament_id: Optional[int] = None) -> list:
        """
        Search Spoolman spools, optionally filtered by filament id. Raises SpoolmanLookupError
        when Spoolman does not answer.

        :param filament_id: Filament id to filter spools by; all spools if None
        :return list: Matching spool dicts, empty when none match
        """
        parts = []
        if filament_id is not None:
            parts.append(f"filament.id={filament_id}")
        query = "&".join(parts)
        path = f"/v1/spool?{query}" if query else "/v1/spool"
        resp = self._lookup(path, "spool list")
        self._learn_native_tags(resp[0] if resp else None)
        return resp

    def external_filaments(self, query: str) -> list:
        """
        SpoolmanDB filaments from Spoolman's own copy whose maker, name and material hold every
        word of a query. Needs Spoolman 0.26 or newer.

        :param query: The words to look for, e.g. "Snapmaker PLA"
        :return list: Matching SpoolmanDB filaments, the first 100 (empty list if none/error)
        """
        cached = self._external_cache.get(query)
        if cached is not None:
            return cached
        # Older Spoolman has no search, so don't ask it on every scan.
        if self.external_search is False:
            return []
        # A Spoolman that has never synced its copy (no internet) fails the search: wait a while.
        now = time.monotonic()
        if (self._external_failed_at is not None
            and now - self._external_failed_at < self.EXTERNAL_RETRY_S):
            return []
        resp = self._spoolman_proxy("GET", f"/v1/external/filament/search?query={quote(query)}"
                                           f"&limit=100", print_error=False)
        if resp is None:
            self._external_failed_at = now
            return []
        found = resp if isinstance(resp, list) else []
        self._external_cache[query] = found
        return found

    def _learn_native_tags(self, record: Any) -> None:
        """
        Note whether Spoolman links tags natively, from a spool record it sent.

        :param record: a spool dict from Spoolman, or None
        """
        if isinstance(record, dict):
            self.native_tags = "tags" in record

    def spools_by_tag(self, uid: Any, archived: bool = False) -> list:
        """
        Find the spools Spoolman has this tag linked to, by its indexed lookup. Raises
        SpoolmanLookupError when Spoolman does not answer.

        :param uid: tag UID, any separators or case
        :param archived: also find an archived spool holding it (Spoolman hides those by default)
        :return list: the spool dicts holding the tag, empty when none does
        """
        norm = _norm_uid(uid)
        # A UID Spoolman does not take is linked to nothing.
        if not _spoolman_uid_ok(norm):
            return []
        path = f"/v1/spool?tag={norm}" + ("&allow_archived=true" if archived else "")
        return [s for s in self._lookup(path, "spool list") if norm in _spool_tag_uids(s)]

    def filaments_by_tag(self, uid: Any) -> list:
        """
        Find the filaments Spoolman has this tag linked to. Raises SpoolmanLookupError when
        Spoolman does not answer.

        :param uid: tag UID, any separators or case
        :return list: the filament dicts holding the tag, empty when none does
        """
        norm = _norm_uid(uid)
        if not _spoolman_uid_ok(norm):
            return []
        return [f for f in self._lookup(f"/v1/filament?tag={norm}", "filament list")
                if norm in _spool_tag_uids(f)]

    def tag_holder_record(self, uid: Any) -> Optional[Tuple[str, dict]]:
        """
        Say which spool (archived ones included) or filament a tag is linked to, if any.

        :param uid: tag UID, any separators or case
        :return Optional[Tuple[str, dict]]: ("spool", record) or ("filament", record), None when
        the tag is free
        """
        spools = self.spools_by_tag(uid, archived=True)
        if spools:
            return "spool", spools[0]
        filaments = self.filaments_by_tag(uid)
        if filaments:
            return "filament", filaments[0]
        return None

    def link_spool_tag(self, spool_id: Any, uid: Any,
                       tag_format: Optional[str] = None) -> Optional[dict]:
        """
        Link a tag to a spool in Spoolman's own tag records.

        :param spool_id: Spoolman spool id
        :param uid: tag UID, any separators or case
        :param tag_format: kind of tag, such as bambu
        :return Optional[dict]: the tag record, or None on failure
        """
        body: Dict[str, Any] = {"uid": _norm_uid(uid)}
        if tag_format:
            body["format"] = tag_format
        return self._spoolman_proxy("POST", f"/v1/spool/{int(spool_id)}/tag", body=body)

    def unlink_spool_tag(self, spool_id: Any, uid: Any) -> bool:
        """
        Unlink a tag from a spool in Spoolman's own tag records.

        Spoolman answers an unlink with 204 and no body, which moonraker's proxy cannot parse and
        reports as a failure, so the spool is read back to see whether the tag is gone.

        :param spool_id: Spoolman spool id
        :param uid: tag UID, any separators or case
        :return bool: True when the spool no longer holds the tag
        """
        norm = _norm_uid(uid)
        if not norm:
            return False
        path = f"/v1/spool/{int(spool_id)}/tag/{norm}"
        self._spoolman_proxy("DELETE", path, print_error=False, log_failure=False)
        spool = self._spoolman_proxy("GET", f"/v1/spool/{int(spool_id)}", print_error=False)
        if (isinstance(spool, dict)
            and norm not in _spool_tag_uids(spool)):
            return True
        self._log().error(f"Spoolman DELETE {path} failed; spool #{spool_id} still holds tag "
                          f"{norm}")
        return False

    def ensure_tag_linked(self, spool_id: Any, spool: Optional[dict], uid: Any,
                          tag_format: Optional[str] = None) -> bool:
        """
        Link a tag to a spool natively, unless something else already holds it.

        :param spool_id: Spoolman spool id
        :param spool: that spool's record, to skip a tag it already carries
        :param uid: tag UID, any separators or case
        :param tag_format: kind of tag, such as bambu
        :return bool: True when this call linked the tag
        """
        norm = _norm_uid(uid)
        if (not norm
            or not _spoolman_uid_ok(norm)
            or norm in _spool_tag_uids(spool or {})
            or not self.has_native_tags()):
            return False
        try:
            holder = self.tag_holder_record(norm)
        except SpoolmanLookupError:
            # Spoolman itself refuses a tag something else holds, so the link is safe to try.
            holder = None
        if holder is not None:
            kind, record = holder
            hid = record.get("id")
            if (kind, hid) == ("spool", spool_id):
                return False
            if kind == "filament":
                # The tag names a filament, not one spool: it stays there by design.
                self._log().debug(f"Spoolman: tag {norm} identifies filament #{hid}, so it "
                                  f"is not linked to spool #{spool_id}")
                return False
            if not record.get("archived"):
                self._log().warning(f"Spoolman: tag {norm} is already linked to spool #{hid}, "
                                    f"so it was not linked to spool #{spool_id}. If this spool "
                                    f"is the right one, use Move it here in Spoolman.")
                return False
            # An archived spool has no use for its tag: the reel it was read on is this one now.
            if not self.unlink_spool_tag(hid, norm):
                return False
            self._log().info(f"Spoolman: moved tag {norm} from archived spool #{hid} to "
                             f"spool #{spool_id}")
        return self.link_spool_tag(spool_id, norm, tag_format) is not None

    #: A reader reporting the same tag again within this many seconds is not reported twice, so a
    #: unit re-reading a tag at rest stays quiet.
    SCAN_REPEAT_S = 30.0

    def report_scan(self, reader_id: str, uid: Any, name: Optional[str] = None,
                    tag_format: Optional[str] = None,
                    now: Optional[float] = None) -> Optional[dict]:
        """
        Tell Spoolman a reader read this tag, for its paired browsers.

        :param reader_id: stable reader id, such as afc-voron-lane1
        :param uid: tag UID, any separators or case
        :param name: reader name the Spoolman UI shows
        :param tag_format: kind of tag, such as bambu
        :param now: monotonic time, for tests
        :return Optional[dict]: Spoolman's answer, or None when not sent or failed
        """
        norm = _norm_uid(uid)
        if (not norm
            or not _spoolman_uid_ok(norm)
            or not self.has_native_tags()):
            return None
        now = time.monotonic() if now is None else now
        last = self._last_scans.get(reader_id)
        if (last is not None
            and last[0] == norm
            and now - last[1] < self.SCAN_REPEAT_S):
            return None
        self._last_scans[reader_id] = (norm, now)
        body: Dict[str, Any] = {"uid": norm, "reader_id": reader_id}
        if name:
            body["name"] = name
        if tag_format:
            body["format"] = tag_format
        return self._spoolman_proxy("POST", "/v1/tag/scan", body=body, print_error=False,
                                    log_failure=False)

    def _log(self) -> Any:
        """
        Return the logger this thread's lines go to (see logging_to).

        :return Any: the per-thread logger, else the moonraker's
        """
        log = getattr(self._thread_log, "logger", None)
        return log if log is not None else self.logger

    def get_or_create_vendor(self, name: str) -> Optional[dict]:
        """
        Return an existing Spoolman vendor by name, creating it if absent. Raises
        SpoolmanLookupError when Spoolman does not answer the lookup.

        :param name: Vendor name to look up or create
        :return dict: The matched or newly created vendor dict
        """
        resp = self._lookup(f"/v1/vendor?name={quote(str(name))}", "vendor list")
        if resp:
            for v in resp:
                if v.get("name", "").strip().lower() == name.strip().lower():
                    return v
            return resp[0]
        return self._spoolman_proxy("POST", "/v1/vendor", body=json.dumps({"name": name}))

    def find_filament(self, vendor_id: Optional[int], name: str, material: Optional[str] = None,
                      color_hex: Optional[str] = None,
                      multi_color_hexes: Optional[Any] = None) -> Optional[dict]:
        """
        Return an existing filament of this vendor, name, material and color, so a new spool of a
        product and color Spoolman knows joins it instead of adding a copy. Raises
        SpoolmanLookupError when Spoolman does not answer.

        :param vendor_id: Spoolman vendor id; None finds nothing
        :param name: filament name, matched without case
        :param material: material, matched without case when given
        :param color_hex: single color hex
        :param multi_color_hexes: list/tuple or comma string of color hexes
        :return Optional[dict]: the filament, or None when none matches
        """
        if (vendor_id is None
            or not name):
            return None
        path = f"/v1/filament?vendor.id={vendor_id}&name={quote(name)}"
        if material:
            path += f"&material={quote(material)}"
        resp = self._lookup(path, "filament list")

        def hexes(*values: Any) -> List[str]:
            """
            Collect color hexes in uppercase without `#`, from lists or comma strings.

            :param values: lists, tuples or comma strings of hexes
            :return List[str]: the hexes, in order
            """
            out = []
            for value in values:
                if isinstance(value, str):
                    value = value.split(",")
                out += [str(c).strip().lstrip("#").upper() for c in value or [] if str(c).strip()]
            return out

        def same(a: Any, b: Optional[str]) -> bool:
            """
            Whether two texts match, ignoring case and surrounding space.

            :param a: the first text, or None
            :param b: the second text, or None
            :return bool: True when they match
            """
            return str(a or "").strip().lower() == str(b or "").strip().lower()

        want = hexes(multi_color_hexes) or hexes(color_hex)
        for f in resp:
            if (not same(f.get("name"), name)
                or (material
                    and not same(f.get("material"), material))):
                continue
            have = hexes(f.get("multi_color_hexes")) or hexes(f.get("color_hex"))
            if (want
                and have == want):
                return f
        return None

    def create_filament(self, name: str, vendor_id: Optional[int] = None,
                        material: Optional[str] = None, density: Optional[float] = None,
                        diameter: Optional[float] = None, color_hex: Optional[str] = None,
                        settings_extruder_temp: Optional[float] = None,
                        settings_bed_temp: Optional[float] = None, weight: Optional[float] = None,
                        spool_weight: Optional[float] = None, article_number: Optional[str] = None,
                        multi_color_hexes: Optional[List[str]] = None,
                        multi_color_direction: Optional[str] = None) -> Optional[dict]:
        """
        Create a Spoolman filament from the given fields.

        :param name: Filament name
        :param vendor_id: Spoolman vendor id
        :param material: Material string
        :param density: Material density (g/cm^3)
        :param diameter: Filament diameter (mm)
        :param color_hex: Single color hex (leading '#' stripped)
        :param settings_extruder_temp: Recommended extruder temperature
        :param settings_bed_temp: Recommended bed temperature
        :param weight: Net filament weight (g)
        :param spool_weight: Empty spool tare weight (g)
        :param article_number: Filament article number / SKU
        :param multi_color_hexes: The color hexes of a multi-color spool
        :param multi_color_direction: Multi-color direction (default 'coaxial')
        :return dict: The created filament dict, or None on failure
        """
        data = {"name": name}
        if vendor_id is not None: data["vendor_id"] = vendor_id
        if material is not None: data["material"] = material
        if density is not None: data["density"] = density
        if diameter is not None: data["diameter"] = diameter
        if color_hex is not None: data["color_hex"] = color_hex.lstrip("#")
        # Spoolman accepts only one of color_hex / multi_color_hexes.
        if multi_color_hexes:
            data.pop("color_hex", None)
            data["multi_color_hexes"] = ",".join(c.lstrip("#") for c in multi_color_hexes)
            data["multi_color_direction"] = multi_color_direction or "coaxial"
        if settings_extruder_temp is not None:
            data["settings_extruder_temp"] = settings_extruder_temp
        if settings_bed_temp is not None: data["settings_bed_temp"] = settings_bed_temp
        if weight is not None: data["weight"] = weight
        if spool_weight is not None: data["spool_weight"] = spool_weight
        if article_number is not None: data["article_number"] = article_number
        return self._spoolman_proxy("POST", "/v1/filament", body=json.dumps(data))

    def update_filament(self, filament_id: int, fields: dict) -> Optional[dict]:
        """
        PATCH a filament with the given fields (used to backfill empties on a matched filament).

        :param filament_id: Spoolman filament id to update
        :param fields: Dict of {field: value} to PATCH
        :return Optional[dict]: PATCH result dict, or None when there's nothing to do
        """
        if not fields:
            return None
        return self._spoolman_proxy("PATCH", f"/v1/filament/{filament_id}", body=fields)

    def create_spool(self, filament_id: int, initial_weight: Optional[float] = None,
                     remaining_weight: Optional[float] = None,
                     spool_weight: Optional[float] = None) -> Optional[dict]:
        """
        Create a Spoolman spool for a filament.

        :param filament_id: Spoolman filament id this spool is made of
        :param initial_weight: Initial net filament weight (g)
        :param remaining_weight: Remaining net filament weight (g)
        :param spool_weight: Empty spool tare weight (g)
        :return dict: The created spool dict, or None on failure
        """
        data = {"filament_id": filament_id}
        if initial_weight is not None: data["initial_weight"] = initial_weight
        if remaining_weight is not None: data["remaining_weight"] = remaining_weight
        if spool_weight is not None: data["spool_weight"] = spool_weight
        return self._spoolman_proxy("POST", "/v1/spool", body=json.dumps(data))

    # Tag UIDs go in 'card_uids' as comma-separated uppercase hex.
    SPOOL_EXTRA_CARD_UIDS = "card_uids"
    SPOOL_EXTRA_FLOW_K = "flow_k"
    # A Bambu reel has a tag on each flange with different chip UIDs but one tray_uid, so binding on
    # it keeps one reel as one record.
    SPOOL_EXTRA_TRAY_UID = "tray_uid"
    FILAMENT_EXTRA_VARIANT = "variant"
    FILAMENT_EXTRA_DRYING_TEMP = "drying_temp_c"
    FILAMENT_EXTRA_DRYING_TIME = "drying_time_h"

    #: Name and type AFC creates each of its extra fields with, by the kind of record it is on.
    EXTRA_FIELDS = {
        "spool": {SPOOL_EXTRA_CARD_UIDS: ("Card UIDs", "text"),
                  SPOOL_EXTRA_FLOW_K: ("Flow K", "float"),
                  SPOOL_EXTRA_TRAY_UID: ("Tray UID", "text")},
        "filament": {FILAMENT_EXTRA_VARIANT: ("Variant", "text"),
                     FILAMENT_EXTRA_DRYING_TEMP: ("Drying temp (C)", "integer"),
                     FILAMENT_EXTRA_DRYING_TIME: ("Drying time (h)", "integer")},
    }

    def _ensure_fields(self, kind: str, *keys: str) -> None:
        """
        Create the extra fields Spoolman does not have yet.

        A field counts as there once Spoolman listed it or took it, so a failed request is made
        again before the next write.

        :param kind: a key of EXTRA_FIELDS, "spool" or "filament"
        :param keys: the fields the next write needs
        """
        missing = [key for key in keys if (kind, key) not in self._known_fields]
        if not missing:
            return
        existing = self._spoolman_proxy("GET", f"/v1/field/{kind}", print_error=False)
        # Without the list nothing says what exists, and a POST would overwrite a field's settings.
        if not isinstance(existing, list):
            return
        listed = {f.get("key") for f in existing if isinstance(f, dict)}
        for key in missing:
            name, field_type = self.EXTRA_FIELDS[kind][key]
            if (key in listed
                or self._spoolman_proxy("POST", f"/v1/field/{kind}/{key}",
                                        body={"name": name,
                                              "field_type": field_type}) is not None):
                self._known_fields.add((kind, key))

    def write_tray_uid(self, spool_id: int, tray_uid: Optional[str]) -> Optional[dict]:
        """
        Record the roll identity (Bambu's 16-byte tray UID) on a spool.

        :param spool_id: Spoolman spool id to update
        :param tray_uid: the tag's tray UID, hex, case-insensitive
        :return Optional[dict]: PATCH result dict, or None when there is nothing to write
        """
        norm = _norm_tray_uid(tray_uid)
        if not norm:
            return None
        self._ensure_fields("spool", self.SPOOL_EXTRA_TRAY_UID)
        return self._patch_spool(spool_id,
                                 extra_updates={self.SPOOL_EXTRA_TRAY_UID: json.dumps(norm)})

    def write_filament_drying(self, filament_id: int, drying_temp: Optional[int],
                              drying_time_h: Optional[int],
                              current_extra: Optional[dict] = None) -> Optional[dict]:
        """
        Store a tag's drying recommendation in the drying filament extra fields.

        :param filament_id: Spoolman filament id to update
        :param drying_temp: Drying temperature (C), or None
        :param drying_time_h: Drying time (hours), or None
        :param current_extra: The filament's existing extra dict, to merge into
        :return Optional[dict]: PATCH result dict, or None when there's nothing to write
        """
        if (not drying_temp
            and not drying_time_h):
            return None
        self._ensure_fields("filament", self.FILAMENT_EXTRA_DRYING_TEMP,
                            self.FILAMENT_EXTRA_DRYING_TIME)
        extra = dict(current_extra or {})
        changed = False
        for key, value in ((self.FILAMENT_EXTRA_DRYING_TEMP, drying_temp),
                           (self.FILAMENT_EXTRA_DRYING_TIME, drying_time_h)):
            if not value:
                continue
            new_val = json.dumps(int(value))
            if extra.get(key) != new_val:
                extra[key] = new_val
                changed = True
        if not changed:
            return None
        return self._spoolman_proxy("PATCH", f"/v1/filament/{filament_id}", body={"extra": extra})

    def write_filament_variant(self, filament_id: int, variant: str,
                               current_extra: Optional[dict] = None) -> Optional[dict]:
        """
        Store the filament sub-type/variant, such as Silk.

        :param filament_id: Spoolman filament id to update
        :param variant: Sub-type/variant string to store
        :param current_extra: The filament's existing extra dict, to merge into
        :return Optional[dict]: PATCH result dict, or None when there's nothing to write
        """
        if not variant:
            return None
        self._ensure_fields("filament", self.FILAMENT_EXTRA_VARIANT)
        extra = dict(current_extra or {})
        new_val = json.dumps(str(variant))
        if extra.get(self.FILAMENT_EXTRA_VARIANT) == new_val:
            return None
        extra[self.FILAMENT_EXTRA_VARIANT] = new_val
        return self._spoolman_proxy("PATCH", f"/v1/filament/{filament_id}", body={"extra": extra})

    def _patch_spool(self, spool_id: int, lot_nr: Optional[str] = None,
                     extra_updates: Optional[dict] = None) -> Optional[dict]:
        """
        PATCH a spool's lot_nr and/or extra fields.

        :param spool_id: Spoolman spool id to update
        :param lot_nr: Lot number (manufacturing date) to set
        :param extra_updates: Dict of extra-field updates to merge in
        :return Optional[dict]: PATCH result dict, or None when there's nothing to write or the
        spool can't be read
        """
        body = {}
        if lot_nr is not None:
            body["lot_nr"] = lot_nr
        if extra_updates:
            spool = self.get_spool(spool_id)
            # Spoolman replaces the whole extra dict, so without the spool's own nothing is sent.
            if spool is None:
                return None
            extra = dict(spool.get("extra") or {})
            extra.update(extra_updates)
            body["extra"] = extra
        if not body:
            return None
        return self._spoolman_proxy("PATCH", f"/v1/spool/{spool_id}", body=body)

    def set_remaining_weight(self, spool_id: int, grams: float) -> Optional[dict]:
        """
        PATCH a spool's remaining net filament weight, in grams.

        :param spool_id: Spoolman spool id
        :param grams: measured remaining net weight, grams
        :return Optional[dict]: PATCH result dict, or None
        """
        if (spool_id in (None, "", 0)
            or grams is None
            or grams < 0):
            return None
        spool = self.get_spool(spool_id) or {}
        initial = spool.get("initial_weight")
        if not initial:
            fil = spool.get("filament") or {}
            initial = fil.get("weight")
        try:
            initial = float(initial) if initial else None
        except (TypeError, ValueError):
            initial = None
        if not initial:
            return None
        used = max(0.0, initial - float(grams))
        return self._spoolman_proxy("PATCH", f"/v1/spool/{spool_id}",
                                    body=json.dumps({"used_weight": round(used, 2)}))

    def write_spool_metadata(self, spool_id: int, lot_nr: Optional[str] = None,
                             uid: Optional[str] = None,
                             tag_format: Optional[str] = None) -> Optional[dict]:
        """
        Write the tag's manufacturing date (-> lot_nr) and NFC UID.

        On a Spoolman that links tags natively (0.27+) the UID is linked to the spool there, and
        any UIDs an older AFC kept in the spool's 'card_uids' extra field are moved over to native
        links too. An older Spoolman keeps the UIDs in 'card_uids' as comma-separated uppercase
        hex.

        :param spool_id: Spoolman spool id to update
        :param lot_nr: Manufacturing date string to store as lot_nr
        :param uid: NFC tag UID to link to the spool
        :param tag_format: kind of tag for the native link, e.g. "bambu"
        :return Optional[dict]: PATCH result dict, or None when there is nothing to write or the
        spool can't be read
        """
        extra = None
        norm = _norm_uid(uid)
        if norm:
            spool = self.get_spool(spool_id)
            if self.has_native_tags():
                self.ensure_tag_linked(spool_id, spool, norm, tag_format)
                extra = self._migrate_card_uids(spool_id, spool or {}, done=norm)
            elif spool is not None:
                self._ensure_fields("spool", self.SPOOL_EXTRA_CARD_UIDS)
                uids = _spool_uids(spool)
                uids.add(norm)
                extra = {self.SPOOL_EXTRA_CARD_UIDS:
                         json.dumps(",".join(sorted(uids)))}
        if (lot_nr is None
            and extra is None):
            return None
        return self._patch_spool(spool_id, lot_nr=lot_nr, extra_updates=extra)

    def _migrate_card_uids(self, spool_id: Any, spool: dict,
                           done: str = "") -> Optional[dict]:
        """
        Move the UIDs in a spool's 'card_uids' extra field to native links, then empty the field.

        A UID another spool already holds stays there (it is warned about once, here), and one
        Spoolman cannot take (not hex) is dropped: native links are the record from now on.

        :param spool_id: Spoolman spool id
        :param spool: that spool's record, as read before this scan's link
        :param done: a UID this scan has already linked
        :return Optional[dict]: extra-field update emptying 'card_uids', or None when it is
        already empty
        """
        legacy = _card_uids(spool)
        if not legacy:
            return None
        for old in sorted(legacy - _spool_tag_uids(spool) - {done}):
            self.ensure_tag_linked(spool_id, spool, old)
        return {self.SPOOL_EXTRA_CARD_UIDS: json.dumps("")}

    def get_spool(self, spool_id: int) -> Optional[dict]:
        """
        Read a spool dict from Spoolman, through moonraker's proxy.

        :param spool_id: Spoolman spool id to fetch
        :return dict: The spool dict, or None if not found
        """
        result = self._spoolman_proxy("GET", f"/v1/spool/{int(spool_id)}")
        if not isinstance(result, dict):
            return None
        self._learn_native_tags(result)
        return result

    def read_flow_k(self, spool_id: int) -> Optional[float]:
        """
        Read flow K from the 'flow_k' extra field.

        :param spool_id: Spoolman spool id to read
        :return float: The stored flow K, or None when the spool has none
        :raises SpoolmanLookupError: when Spoolman does not send the spool
        """
        spool = self.get_spool(spool_id)
        if not spool:
            error_str = f"Spoolman did not send spool {spool_id}"
            raise SpoolmanLookupError(error_str)
        raw = (spool.get("extra") or {}).get(self.SPOOL_EXTRA_FLOW_K)
        if (raw is not None
            and raw != ""):
            try:
                return float(json.loads(raw))
            except (ValueError, TypeError):
                pass
        return None

    def write_flow_k(self, spool_id: int, k: float) -> Optional[dict]:
        """
        Persist a calibrated flow K to the 'flow_k' extra field.

        :param spool_id: Spoolman spool id to update
        :param k: Flow K value to store (rounded to 6 decimals)
        :return Optional[dict]: PATCH result dict, or None when the spool can't be read
        """
        self._ensure_fields("spool", self.SPOOL_EXTRA_FLOW_K)
        spool = self.get_spool(spool_id)
        if not spool:
            return None
        extra = dict(spool.get("extra") or {})
        extra[self.SPOOL_EXTRA_FLOW_K] = json.dumps(round(float(k), 6))
        return self._spoolman_proxy("PATCH", f"/v1/spool/{spool_id}", body={"extra": extra})

MATERIAL_DENSITY = {
    'pla':     1.24,
    'plahf':   1.24,
    'pla+':    1.24,
    'plapro':  1.24,
    'plasilk': 1.24,
    # Matte PLA is likely denser than plain PLA, but 1.24 stands until it is properly measured (an
    # unreliable 1.32 was withdrawn).
    'plamatte':1.24,
    'placf':   1.30,
    'plagf':   1.30,
    'petg':    1.27,
    'pet':     1.34,
    'petgcf':  1.32,
    'petgf':   1.32,
    'tpu':     1.21,
    'tpu95':   1.21,
    'tpu85':   1.18,
    'abs':     1.04,
    'abscf':   1.13,
    'absgf':   1.13,
    'asa':     1.07,
    'asacf':   1.14,
    'pc':      1.20,
    'pccf':    1.28,
    'pa':      1.13,
    'nylon':   1.13,
    'pacf':    1.16,
    'pagf':    1.20,
    'pa6':     1.14,
    'pa6cf':   1.20,
    'pa12':    1.01,
    'peek':    1.30,
    'pps':     1.34,
    'ppscf':   1.42,
    'hips':    1.04,
    'pva':     1.23,
    'bvoh':    1.10,
}

# Bed temperature by material, since Bambu tags nearly always write zero there.
MATERIAL_BED_TEMP = {
    'pla':     55,
    'plahf':   55,
    'pla+':    55,
    'plapro':  55,
    'plasilk': 55,
    'plamatte':55,
    'placf':   55,
    'plagf':   55,
    'petg':    70,
    'pet':     70,
    'petgcf':  70,
    'petgf':   70,
    'tpu':     35,
    'tpu95':   35,
    'tpu85':   35,
    'abs':     90,
    'abscf':   90,
    'absgf':   90,
    'asa':     90,
    'asacf':   90,
    'pc':     100,
    'pccf':   100,
    'pctg':    70,
    'pa':     100,
    'nylon':  100,
    'pacf':   100,
    'pagf':   100,
    'pa6':    100,
    'pa6cf':  100,
    'pa12':   100,
    'ppa':    100,
    'pps':    100,
    'ppscf':  100,
    'hips':   100,
    'pva':     45,
    'bvoh':    45,
    # No PEEK row on purpose: this hardware cannot reach it, so it returns None.
}


def bed_temp_for_material(material: str) -> Optional[int]:
    """
    Return a default bed temperature (C) for a material string, or None.

    :param material: Material string (any casing/separators)
    :return Optional[int]: Bed temperature in C, or None when unknown
    """
    if not material:
        return None
    key = material.strip().lower()
    for ch in (' ', '-', '_', '/'):
        key = key.replace(ch, '')
    if key in MATERIAL_BED_TEMP:
        return MATERIAL_BED_TEMP[key]
    for k in sorted(MATERIAL_BED_TEMP, key=len, reverse=True):
        if key.startswith(k):
            return MATERIAL_BED_TEMP[k]
    return None


def _norm_uid(uid: Any) -> str:
    """
    Normalize an RFID UID for comparison: drop separators, upper-case.

    :param uid: Raw UID (any separators / casing)
    :return str: Separator-free uppercase UID ('' if uid is empty)
    """
    return re.sub(r'[\s:_\-]', '', str(uid or '')).strip().upper()


# Captured at import so this doesn't depend on the global SpoolmanClient name.
_CARD_UIDS_FIELD = SpoolmanClient.SPOOL_EXTRA_CARD_UIDS
#: What Spoolman accepts as a tag UID once separators are stripped.
_HEX_UID = re.compile(r"[0-9A-F]+")


def _spoolman_uid_ok(norm: str) -> bool:
    """
    Whether Spoolman takes this normalized UID: hex, whole bytes, at most 64 characters.

    :param norm: UID from _norm_uid
    :return bool: True when Spoolman accepts it
    """
    return (bool(_HEX_UID.fullmatch(norm or ""))
            and len(norm) % 2 == 0
            and len(norm) <= 64)


def _version_tuple(version: Any) -> Optional[Tuple[int, int]]:
    """
    Read (major, minor) from a version string such as "0.27.1".

    :param version: version string
    :return Optional[Tuple[int, int]]: the pair, or None when it does not parse
    """
    m = re.match(r"\s*v?(\d+)\.(\d+)", str(version or ""))
    return (int(m.group(1)), int(m.group(2))) if m else None
_TRAY_UID_FIELD = SpoolmanClient.SPOOL_EXTRA_TRAY_UID


def _decode_extra(extra: Optional[dict], key: str) -> Any:
    """
    JSON-decode a Spoolman extra-field value; return None when absent.

    :param extra: A spool/filament 'extra' dict (or None)
    :param key: Extra-field key to read
    :return Any: Decoded value, the raw string if not JSON, or None when absent
    """
    raw = (extra or {}).get(key)
    if raw in (None, ""):
        return None
    try:
        return json.loads(raw)
    except (ValueError, TypeError):
        return raw


def _card_uids(spool: dict) -> set:
    """
    Return the normalized NFC UIDs in a spool's 'card_uids' extra field.

    :param spool: Spoolman spool dict
    :return set: Normalized UID strings in card_uids
    """
    extra = spool.get("extra") or {}
    uids = set()
    val = _decode_extra(extra, _CARD_UIDS_FIELD)
    if val is not None:
        for part in str(val).split(","):
            n = _norm_uid(part)
            if n:
                uids.add(n)
    return uids


def _spool_tag_uids(record: dict) -> set:
    """
    Return the normalized UIDs of the tags Spoolman links to a record natively.

    :param record: Spoolman spool or filament dict (0.27+ has a 'tags' list).
    :return set: Normalized UID strings of its linked tags
    """
    uids = set()
    for tag in record.get("tags") or []:
        n = _norm_uid(tag.get("uid") if isinstance(tag, dict) else "")
        if n:
            uids.add(n)
    return uids


def _spool_uids(spool: dict) -> set:
    """
    Return the set of normalized NFC UIDs a spool carries.

    :param spool: Spoolman spool dict
    :return set: Normalized UID strings carried by the spool
    """
    return _card_uids(spool) | _spool_tag_uids(spool)


def _norm_tray_uid(tray_uid: Any) -> str:
    """
    Normalize a Bambu tray UID for comparison: lowercase hex, no spaces.

    :param tray_uid: raw tray UID from a tag read or a spool record
    :return str: normalized tray UID, or "" if unusable
    """
    if not tray_uid:
        return ""
    s = "".join(str(tray_uid).split()).replace(":", "").replace("-", "")
    s = s.strip().lower()
    # All-zero is what an unread field looks like, not a roll.
    if (not s
        or not all(c in "0123456789abcdef" for c in s)
        or not s.strip("0")):
        return ""
    return s


def _spool_tray_uid(spool: dict) -> str:
    """
    Return the roll identity stored on a spool, normalized, or "".

    :param spool: Spoolman spool dict
    :return str: normalized tray UID, or "" when the spool carries none
    """
    return _norm_tray_uid(_decode_extra(spool.get("extra") or {}, _TRAY_UID_FIELD))


def match_spool_for_tag(client: SpoolmanClient, uid: Any, tray_uid: Any = "") -> tuple:
    """
    Find the Spoolman spool a tag read belongs to: the roll, then the tag. Raises
    SpoolmanLookupError when Spoolman does not answer.

    :param client: SpoolmanClient used for the lookups
    :param uid: the 4-byte chip UID read from the tag
    :param tray_uid: the roll identity, when the tag carries one
    :return tuple: (spool or None, True if matched by the roll, the id of a different spool that is
    the same physical reel, or None)
    """
    tray = _norm_tray_uid(tray_uid)
    uid_n = _norm_uid(uid)
    if (not tray
        and uid_n
        and _client_native_tags(client)):
        # Spoolman's indexed lookup.
        hits = client.spools_by_tag(uid_n)
        if hits:
            return hits[0], False, None
    spools = client.search_spools()
    by_tray = [s for s in spools if (tray
                                     and _spool_tray_uid(s) == tray)]
    by_uid = [s for s in spools if (uid_n
                                    and uid_n in _spool_uids(s))]
    if len(by_tray) == 1:
        spool = by_tray[0]
        dupe = next((s.get("id") for s in by_uid
                     if s.get("id") != spool.get("id")), None)
        return spool, True, dupe
    if len(by_tray) > 1:
        # Two records carry one roll id.
        spool = by_uid[0] if by_uid else None
        dupe = next((s.get("id") for s in by_tray
                     if (spool is None
                         or s.get("id") != spool.get("id"))), None)
        return spool, False, dupe
    if by_uid:
        return by_uid[0], False, None
    if (uid_n
        and _client_native_tags(client)):
        # A tag can name a filament rather than one spool: its only spool is this reel.
        _filament, fil_spools = filament_for_tag(client, uid_n)
        if len(fil_spools) == 1:
            return fil_spools[0], False, None
    return None, False, None


def _client_native_tags(client: Any) -> bool:
    """
    Whether a Spoolman client links tags natively, asking the server once when unknown.

    :param client: SpoolmanClient (or anything with a native_tags attribute)
    :return bool: True when tags can be linked natively
    """
    ask = getattr(client, "has_native_tags", None)
    if callable(ask):
        return bool(ask())
    return bool(getattr(client, "native_tags", None))


def filament_for_tag(client: Any, uid: Any) -> Tuple[Optional[dict], list]:
    """
    Find the filament a tag is linked to in Spoolman, and that filament's spools. Raises
    SpoolmanLookupError when Spoolman does not answer.

    :param client: SpoolmanClient used for the lookups
    :param uid: tag UID
    :return Tuple[Optional[dict], list]: (filament or None, its non-archived spools)
    """
    filaments = client.filaments_by_tag(uid)
    if not filaments:
        return None, []
    filament = filaments[0]
    return filament, client.search_spools(filament_id=filament.get("id"))


#: Spool fields the kept record takes from the duplicate when it has none.
_MERGE_FILL_FIELDS = ("initial_weight", "spool_weight", "price", "location", "lot_nr")

_merge_lock = threading.Lock()


def _spool_material(spool: dict) -> str:
    """
    :param spool: Spoolman spool dict
    :return str: its filament's material, lowercase, or "" when unknown
    """
    return str((spool.get("filament") or {}).get("material") or "").strip().lower()


def _merged_used_weight(keep: dict, dupe: dict) -> Optional[float]:
    """
    The used weight for the merged record: the larger of the two.

    :param keep: the record that stays
    :param dupe: the record being merged into it
    :return Optional[float]: the used weight to write, None when it is already right
    """
    def used(spool: dict) -> float:
        """
        The used weight a spool record holds.

        :param spool: Spoolman spool dict
        :return float: its used weight, 0 when missing or not a number
        """
        try:
            return float(spool.get("used_weight") or 0)
        except (TypeError, ValueError):
            return 0.0

    if used(dupe) > used(keep):
        return round(used(dupe), 2)
    return None


def merge_duplicate_spool(client: SpoolmanClient, keep: dict, dupe_id: Any,
                          tray_uid: Any, logger: Any, prefix: str) -> Optional[dict]:
    """
    Merge a second Spoolman record of the same physical reel into the first.

    :param client: SpoolmanClient for the writes
    :param keep: the record the roll id matched
    :param dupe_id: id of the other record holding this reel's chip UID
    :param tray_uid: the roll id read from the tag
    :param logger: logger-shaped sink
    :param prefix: log prefix, such as the unit's name
    :return Optional[dict]: the kept record after the merge, None when nothing was merged
    """
    keep_id = keep.get("id")
    with _merge_lock:
        dupe = client.get_spool(dupe_id)
        if (not isinstance(dupe, dict)
            or dupe.get("archived")):
            return None
        keep = client.get_spool(keep_id) or keep
        tray = _norm_tray_uid(tray_uid) or _spool_tray_uid(keep)
        dupe_tray = _spool_tray_uid(dupe)
        if (dupe_tray
            and tray
            and dupe_tray != tray):
            logger.warning(f"{prefix}: spool #{dupe_id} holds a tag of this reel but is "
                           f"recorded against roll {dupe_tray}, not {tray}; not merged "
                           f"into #{keep_id}. One of its tags is on the wrong spool.")
            return None
        keep_mat = _spool_material(keep)
        dupe_mat = _spool_material(dupe)
        if (keep_mat
            and dupe_mat
            and keep_mat != dupe_mat):
            logger.warning(f"{prefix}: spool #{dupe_id} ({dupe_mat}) holds a tag of this "
                           f"reel but #{keep_id} is {keep_mat}; not merged. One of them "
                           f"is on the wrong filament.")
            return None

        # Spoolman lets a tag belong to one spool only, so release the duplicate's native tags
        # before the kept record takes them.
        native = client.has_native_tags()
        released = sorted(_spool_tag_uids(dupe) - _spool_tag_uids(keep))
        for uid in released:
            client.unlink_spool_tag(dupe_id, uid)
        # On a native Spoolman the UIDs an older AFC kept in card_uids are linked too.
        moved_tags = released
        if native:
            moved_tags = sorted(u for u in (_spool_uids(dupe) | _card_uids(keep))
                                - _spool_tag_uids(keep) if _spoolman_uid_ok(u))

        body: Dict[str, Any] = {}
        extra = dict(keep.get("extra") or {})
        for key, value in (dupe.get("extra") or {}).items():
            if extra.get(key) in (None, ""):
                extra[key] = value
        uids = _spool_uids(keep) | _spool_uids(dupe)
        if not native:
            if uids:
                extra[_CARD_UIDS_FIELD] = json.dumps(",".join(sorted(uids)))
        elif extra.get(_CARD_UIDS_FIELD) not in (None, ""):
            extra[_CARD_UIDS_FIELD] = json.dumps("")
        if tray:
            extra[_TRAY_UID_FIELD] = json.dumps(tray)
        if extra != (keep.get("extra") or {}):
            body["extra"] = extra
        used = _merged_used_weight(keep, dupe)
        if used is not None:
            body["used_weight"] = used
        for field in _MERGE_FILL_FIELDS:
            if (keep.get(field) in (None, "")
                and dupe.get(field) not in (None, "")):
                body[field] = dupe[field]
        first = [s.get("first_used") for s in (keep, dupe) if s.get("first_used")]
        if (first
            and min(first) != keep.get("first_used")):
            body["first_used"] = min(first)
        last = [s.get("last_used") for s in (keep, dupe) if s.get("last_used")]
        if (last
            and max(last) != keep.get("last_used")):
            body["last_used"] = max(last)
        merged = keep
        if body:
            merged = client._spoolman_proxy("PATCH", f"/v1/spool/{keep_id}", body=body)
            if not isinstance(merged, dict):
                logger.warning(f"{prefix}: merging spool #{dupe_id} into #{keep_id} failed "
                               f"while updating #{keep_id}; it is tried again on the next "
                               f"read of this reel")
                return None
        for uid in moved_tags:
            client.link_spool_tag(keep_id, uid)

        note = f"Merged into spool #{keep_id} by AFC: the same reel, a tag on each side."
        old_comment = str(dupe.get("comment") or "").strip()
        comment = f"{old_comment}\n{note}" if old_comment else note
        archived = client._spoolman_proxy("PATCH", f"/v1/spool/{int(dupe_id)}",
                                          body={"archived": True, "comment": comment})
        if archived is None:
            logger.warning(f"{prefix}: spool #{dupe_id} was merged into #{keep_id} but "
                           f"archiving it failed; archive it in Spoolman")
        used_note = (f"used weight {body['used_weight']:g} g from #{dupe_id}"
                     if "used_weight" in body else f"kept #{keep_id}'s used weight")
        logger.info(f"{prefix}: spool #{dupe_id} was the same physical reel as "
                    f"#{keep_id} (a tag on each side); merged it into #{keep_id} "
                    f"({used_note}, the larger of the two) and archived #{dupe_id}")
        return merged


_spoolman_client: Optional[SpoolmanClient] = None


def _cached_spoolman_client(afc: Any) -> Optional["SpoolmanClient"]:
    """
    Return the one SpoolmanClient for AFC's moonraker, not one per call.

    :param afc: AFC main object (needs .moonraker)
    :return Optional[SpoolmanClient]: the shared client, or None when there is no afc or it has no
    moonraker to talk through
    """
    global _spoolman_client
    moonraker = getattr(afc, "moonraker", None)
    if moonraker is None:
        return None
    if (_spoolman_client is None
        or _spoolman_client._mr is not moonraker):
        _spoolman_client = SpoolmanClient(moonraker)
    return _spoolman_client


#: Spoolman's free-form tag 'format' for each chip family a reader reports.
TAG_FORMATS = {"MifareClassic1k": "mifare_classic", "MifareUltralight": "ntag"}

#: Spoolman's tag format for the brands whose read-only tags only their own layout decodes.
BRAND_TAG_FORMATS = {"bambu": "bambu", "bambu lab": "bambu", "creality": "creality",
                     "qidi": "qidi", "prusa": "prusa"}


def spoolman_tag_format(slot_info: Optional[dict]) -> Optional[str]:
    """
    Name a tag the way Spoolman lists tag formats: the brand for a vendor's own read-only tags,
    else the chip family.

    :param slot_info: decoded tag values (brand, tag_type)
    :return Optional[str]: the format, or None when nothing says
    """
    info = slot_info or {}
    brand = str(info.get("brand") or "").strip().lower()
    return BRAND_TAG_FORMATS.get(brand) or TAG_FORMATS.get(info.get("tag_type") or "")


def scan_reader(lane_name: str) -> Tuple[str, str]:
    """
    Name the Spoolman reader for a lane: one per lane, per printer.

    :param lane_name: AFC lane name
    :return Tuple[str, str]: (reader_id, display name), each at most 64 chars
    """
    host = re.sub(r"[^A-Za-z0-9._:-]", "-", socket.gethostname() or "") or "printer"
    lane = re.sub(r"[^A-Za-z0-9._:-]", "-", str(lane_name or "")) or "lane"
    return f"afc-{host}-{lane}"[:64], f"{host} {lane_name}"[:64]


def report_tag_scan(client: Any, lane_name: str, uid: Any,
                    tag_format: Optional[str] = None) -> None:
    """
    Report a lane's tag read to Spoolman.

    :param client: SpoolmanClient, or None when there is none
    :param lane_name: AFC lane the tag was read on
    :param uid: tag UID
    :param tag_format: kind of tag, such as bambu
    """
    if client is None:
        return
    reader_id, name = scan_reader(lane_name)
    client.report_scan(reader_id, uid, name, tag_format)


def density_for_material(material: str) -> float:
    """
    Return Spoolman density (g/cm^3) for a material string.

    :param material: Material string (any casing/separators)
    :return float: Density in g/cm^3 (1.24 fallback for unknown materials).
    """
    if not material:
        return 1.24
    key = material.strip().lower()
    for ch in (' ', '-', '_', '/'):
        key = key.replace(ch, '')
    if key in MATERIAL_DENSITY:
        return MATERIAL_DENSITY[key]
    for k in sorted(MATERIAL_DENSITY, key=len, reverse=True):
        if key.startswith(k):
            return MATERIAL_DENSITY[k]
    return 1.24


def build_filament_name(brand: str, material: str, sub_type: str) -> str:
    """
    Build the product/display name from a decoded tag.

    :param brand: Filament brand (may be "")
    :param material: Base material such as "PLA" (may be "")
    :param sub_type: Variant/sub-type such as "Basic" or "Matte" (may be "")
    :return str: The joined name, or "" when nothing is known
    """
    parts = []
    if brand:
        parts.append(brand)
    if (material
        and not (sub_type
                 and material.lower() in sub_type.lower())):
        parts.append(material)
    if sub_type:
        parts.append(sub_type)
    return " ".join(parts).strip()


#: Bambu's multi-color filaments by the material variant id on the tag: Spoolman's
#: multi_color_direction and every color, as Bambu Studio's filament color list gives them.
BAMBU_MULTI_COLORS: Dict[str, Tuple[str, Tuple[str, ...]]] = {
    "A00-M0": ("longitudinal", ("9cdbd9", "ffffff")),  # PLA Basic Arctic Whisper
    "A00-M1": ("longitudinal", ("e94b3c", "ffffff")),  # PLA Basic Solar Breeze
    "A00-M2": ("longitudinal", ("307fe2", "54ff9b")),  # PLA Basic Ocean to Meadow
    "A00-M3": ("longitudinal", ("f78f77", "e4505a")),  # PLA Basic Pink Citrus
    "A00-M4": ("longitudinal", ("b6ff43", "4ec939")),  # PLA Basic Mint Lime
    "A00-M5": ("longitudinal", ("6fcaef", "8573dd")),  # PLA Basic Blueberry Bubblegum
    "A00-M6": ("longitudinal", ("ce4406", "ed9558")),  # PLA Basic Dusk Glare
    "A00-M7": ("longitudinal", ("e7c1d5", "8ec9e9")),  # PLA Basic Cotton Candy Cloud
    "A05-M1": ("longitudinal", ("f772a4", "00918b")),  # PLA Silk South Beach
    "A05-M4": ("longitudinal", ("7f3696", "006ec9")),  # PLA Silk Aurora Purple
    "A05-M8": ("longitudinal", ("ec984c", "6cd4bc", "a66eb9", "d87694")),  # PLA Silk Dawn Radiance
    "A05-T1": ("coaxial", ("ff9425", "c16784")),  # PLA Silk Gilded Rose
    "A05-T2": ("coaxial", ("0047bb", "7d1b49")),  # PLA Silk Midnight Blaze
    "A05-T3": ("coaxial", ("0047bb", "bb22a3")),  # PLA Silk Neon City
    "A05-T4": ("coaxial", ("418fde", "70c884")),  # PLA Silk Blue Hawaii
    "A05-T5": ("coaxial", ("000000", "a34342")),  # PLA Silk Velvet Eclipse
    "A05-T7": ("coaxial", ("720062", "3a913f")),  # PLA Silk Mystic Magenta
    "A05-T9": ("coaxial", ("00629b", "000000")),  # PLA Silk Phantom Blue
    "U03-M0": ("longitudinal", ("40b6e4", "ffffff")),  # TPU 90A Frozen
    "U03-M1": ("longitudinal", ("d21b3c", "f1aaa8")),  # TPU 90A Blaze
}

#: A Bambu color code's letter says how a multi-color spool the table doesn't list yet runs.
_BAMBU_CODE_DIRECTION = {"M": "longitudinal", "T": "coaxial"}

#: A Bambu material variant id: the material id without its "GF", then the color code.
_BAMBU_VARIANT_ID = re.compile(r"^([A-Z]\d{2})-([A-Z])\w*$")


def _bambu_tag(slot_info: dict) -> bool:
    """
    Whether a tag is Bambu's: a Bambu bay's record names no brand.

    :param slot_info: A slot_info dict, or a Bambu bay's record
    :return bool: True for a Bambu tag
    """
    brand = str(slot_info.get("brand") or "").lower()
    return (not brand
            or "bambu" in brand)


def bambu_variant_id(slot_info: Optional[dict]) -> str:
    """
    The Bambu material variant id a tag names, e.g. `A00-M7`.

    :param slot_info: A slot_info dict, or a Bambu bay's record
    :return str: The variant id, or "" when the tag names none
    """
    info = slot_info or {}
    if not _bambu_tag(info):
        return ""
    for key in ("variant_id", "sku"):
        value = str(info.get(key) or "").strip().upper()
        if _BAMBU_VARIANT_ID.match(value):
            return value
    return ""


def _first_tag_color(slot_info: dict) -> str:
    """
    The tag's first color as lowercase hex with no `#`.

    :param slot_info: A slot_info dict, or a Bambu bay's record
    :return str: The color, or "" when the tag gives none
    """
    colors = slot_info.get("multi_color") or [slot_info.get("color_hex") or slot_info.get("color")]
    first = str(colors[0] or "").lstrip("#").lower() if colors else ""
    if (not first
        and slot_info.get("color_black")):
        first = "000000"
    return first


def bambu_multi_color(slot_info: Optional[dict]) -> Optional[Tuple[str, Tuple[str, ...]]]:
    """
    Bambu's entry for a multi-color spool: how its colors run and every color.

    Found by the tag's variant id, or else by its material id and first color, since some tags
    spell the color code longer than Bambu Studio's list does (A00-D00 for D0). No single-color
    Bambu filament shares a material and first color with a multi-color one. Midnight Blaze
    and Neon City share a first color, so that match gives the direction with no colors.

    :param slot_info: A slot_info dict, or a Bambu bay's record
    :return Optional[tuple]: (multi_color_direction, colors), or None for no multi-color spool
    """
    info = slot_info or {}
    variant = bambu_variant_id(info)
    if variant in BAMBU_MULTI_COLORS:
        return BAMBU_MULTI_COLORS[variant]
    if not _bambu_tag(info):
        return None
    material_id = str(info.get("material_id") or info.get("sku") or "").strip().upper()
    if (not material_id.startswith("GF")
        and variant):
        material_id = "GF" + variant.split("-", 1)[0]
    first = _first_tag_color(info)
    if (not material_id.startswith("GF")
        or not first):
        return None
    prefix = material_id[2:] + "-"
    hits = [entry for key, entry in BAMBU_MULTI_COLORS.items()
            if (key.startswith(prefix)
                and entry[1][0] == first)]
    if len(hits) == 1:
        return hits[0]
    directions = {direction for direction, _colors in hits}
    if len(directions) == 1:
        return directions.pop(), ()
    return None


def multi_color_direction(slot_info: Optional[dict]) -> str:
    """
    Spoolman's multi_color_direction for a multi-color tag.

    A Bambu tag's variant id gives it, from Bambu's own list or its color code's letter. Another
    brand's tag may say it itself. Without either, silk is taken as running its colors side by side,
    anything else as a gradient.

    :param slot_info: The AFC slot_info dict
    :return str: `coaxial` or `longitudinal`
    """
    entry = bambu_multi_color(slot_info)
    if entry is not None:
        return entry[0]
    found = str((slot_info or {}).get("multi_color_direction") or "")
    if found in ("coaxial", "longitudinal"):
        return found
    match = _BAMBU_VARIANT_ID.match(bambu_variant_id(slot_info))
    if (match
        and match.group(2) in _BAMBU_CODE_DIRECTION):
        return _BAMBU_CODE_DIRECTION[match.group(2)]
    name = " ".join(str((slot_info or {}).get(k) or "") for k in ("material", "sub_type"))
    return "coaxial" if "silk" in name.lower() else "longitudinal"


def spoolmandb_multi_color_direction(client: Any, slot_info: dict) -> Optional[str]:
    """
    How another brand's multi-color spool runs its colors, from SpoolmanDB: the filaments of its
    brand and material that hold every color the tag gives, if they all agree.

    :param client: The SpoolmanClient
    :param slot_info: The AFC slot_info dict
    :return Optional[str]: `coaxial` or `longitudinal`, or None when SpoolmanDB doesn't say
    """
    if _bambu_tag(slot_info):
        return None
    colors = {str(c).lstrip("#").lower() for c in (slot_info.get("multi_color") or []) if c}
    brand = str(slot_info.get("brand") or "").strip()
    material = str(slot_info.get("material") or "").strip()
    if (len(colors) < 2
        or not material):
        return None
    directions = set()
    for filament in client.external_filaments(f"{brand} {material}"):
        hexes = {str(h).lower() for h in (filament.get("color_hexes") or [])}
        if (colors <= hexes
            and filament.get("multi_color_direction") in ("coaxial", "longitudinal")):
            directions.add(filament["multi_color_direction"])
    return directions.pop() if len(directions) == 1 else None


def map_tag_to_slot_info(tag: dict) -> dict:
    """
    Convert a host-side ``read_tag()`` result to the shared AFC slot_info.

    :param tag: Raw dict from ``read_tag()`` (uid, sak, tag_type, filament)
    :return dict: The AFC slot_info dict
    """
    f = (tag or {}).get("filament") or {}
    argb = f.get("color_argb")
    color_hex = f"{argb & 0xFFFFFF:06x}" if argb is not None else ""
    colors = f.get("colors_argb")
    if colors:
        multi_color = []
        for c in colors:
            if c is None:
                continue
            hx = f"{c & 0xFFFFFF:06x}"
            if hx not in multi_color:
                multi_color.append(hx)
    else:
        multi_color = [color_hex] if color_hex else []
    ext_min, ext_max = f.get("hotend_min_c"), f.get("hotend_max_c")
    if (ext_min
        and ext_max):
        ext_temp = (int(ext_min) + int(ext_max)) // 2
    elif ext_max:
        ext_temp = int(ext_max)
    else:
        ext_temp = None
    # Brand comes from the decode only.
    info = {
        "material": f.get("type", "") or "",
        "color_hex": color_hex,
        "multi_color": multi_color,
        "is_dual_color": len(multi_color) >= 2,
        "sku": f.get("sku", "") or "",
        "brand": f.get("manufacturer") or "",
        "sub_type": f.get("detailed", "") or "",
        "diameter": f.get("diameter_mm", 1.75) or 1.75,
        "extruder_temp": ext_temp,
        "bed_temp": f.get("bed_temp_c"),
        "mfg_date": f.get("production", "") or "",
        "uid": (tag or {}).get("uid", "") or "",
        "weight_g": f.get("weight_g"),
    }
    if ext_min:
        info["extruder_temp_min"] = int(ext_min)
    if ext_max:
        info["extruder_temp_max"] = int(ext_max)
    if argb is not None:
        alpha = (argb >> 24) & 0xFF
        if alpha != 0xFF:
            info["color_alpha"] = alpha
    for src, dst in (("serial", "serial"), ("tray_uid", "tray_uid"), ("density", "density"),
                     ("drying_temp_c", "drying_temp"), ("drying_time_h", "drying_time_h"),
                     ("color_count", "color_count"), ("nozzle_diameter", "nozzle_diameter"),
                     ("spool_width_mm", "spool_width_mm"), ("length_m", "length_m"), ("td", "td"),
                     ("variant_id", "variant_id"), ("material_id", "material_id"),
                     ("multi_color_direction", "multi_color_direction")):
        v = f.get(src)
        if v not in (None, "", 0):
            info[dst] = v
    # A tag holds two colors at most; Bambu's list has every color of the spool.
    entry = bambu_multi_color(info)
    if (entry
        and len(entry[1]) > len(multi_color)):
        info["multi_color"] = list(entry[1])
        info["is_dual_color"] = True
    tag_type = (tag or {}).get("tag_type")
    if tag_type:
        info["tag_type"] = tag_type
    return info


def make_tag_record(slot_info: Optional[dict], scan_time: float, decoded: bool = True,
                    uid: str = "", tag_type: str = "") -> dict:
    """
    Build the uniform per-slot "last read" record for ``get_status``.

    :param slot_info: The decoded slot_info (None/{} for a failed decode)
    :param scan_time: Wall-clock time of the read (``time.time()``).
    :param decoded: Whether the tag payload was decoded
    :param uid: UID override for a failed decode (slot_info wins when present)
    :param tag_type: Tag type override for a failed decode
    :return dict: The status record (empty/None fields dropped)
    """
    rec = {}
    for k, v in (slot_info or {}).items():
        if v in (None, "", []):
            continue
        rec[k] = v
    if (uid
        and not rec.get("uid")):
        rec["uid"] = uid
    if (tag_type
        and not rec.get("tag_type")):
        rec["tag_type"] = tag_type
    rec["decoded"] = bool(decoded)
    rec["scan_time"] = round(float(scan_time), 3)
    return rec


def format_tag_summary(slot_info: dict, header: str) -> str:
    """
    Build the console read-out for a decoded tag (shared U1 scan format).

    :param slot_info: The decoded (optionally Spoolman-enriched) slot_info dict
    :param header: The first, un-indented line, such as the reader and lane
    :return str: The formatted multi-line summary
    """
    brand = slot_info.get("brand", "") or ""
    material = slot_info.get("material", "") or ""
    name = slot_info.get("display_name") or build_filament_name(brand, material,
                                                                slot_info.get("sub_type", "") or "")
    multi = [c for c in (slot_info.get("multi_color") or []) if c]
    if multi:
        color = " + ".join(f'#{c.lstrip("#")}' for c in multi)
    else:
        hexv = (slot_info.get("color_hex", "") or "").lstrip("#")
        color = f"#{hexv}" if hexv else ""
    ext = slot_info.get("extruder_temp")
    ext_min = slot_info.get("extruder_temp_min")
    ext_max = slot_info.get("extruder_temp_max")
    bed = slot_info.get("bed_temp")
    diameter = slot_info.get("diameter")
    remaining = slot_info.get("remaining_weight")
    spool_id = slot_info.get("spool_id")
    lines = [header]
    if name:
        lines.append(f"  Name: {name}")
    if brand:
        lines.append(f"  Brand: {brand}")
    if material:
        lines.append(f"  Material: {material}")
    if color:
        lines.append(f"  Color: {color}")
    if diameter:
        lines.append(f"  Diameter: {diameter}mm")
    density = slot_info.get("density")
    if density:
        lines.append(f"  Density: {density}g/cm³")
    if ext:
        if (ext_min
            and ext_max):
            lines.append(f"  Nozzle temp: {ext}°C ({ext_min}-{ext_max})")
        else:
            lines.append(f"  Nozzle temp: {ext}°C")
    if bed:
        lines.append(f"  Bed temp: {bed}°C")
    drying_temp = slot_info.get("drying_temp")
    drying_time = slot_info.get("drying_time_h")
    if (drying_temp
        or drying_time):
        drying = f"{drying_temp}°C" if drying_temp else "?"
        if drying_time:
            drying += f" for {drying_time}h"
        lines.append(f"  Drying: {drying}")
    weight_g = slot_info.get("weight_g")
    if weight_g:
        lines.append(f"  Tag weight: {weight_g}g")
    length_m = slot_info.get("length_m")
    if length_m:
        lines.append(f"  Length: {length_m}m")
    if remaining is not None:
        lines.append(f"  Remaining: {round(float(remaining))}g")
    sku = slot_info.get("sku")
    if sku:
        lines.append(f"  SKU: {sku}")
    serial = slot_info.get("serial")
    if serial:
        lines.append(f"  Serial: {serial}")
    mfg_date = slot_info.get("mfg_date")
    if mfg_date:
        lines.append(f"  Mfg date: {mfg_date}")
    # A bare-UID read keeps the summary at the header so callers can skip it.
    uid = slot_info.get("uid")
    if (uid
        and len(lines) > 1):
        lines.append(f"  Tag UID: {uid}")
    if spool_id:
        lines.append(f"  Spoolman ID: {spool_id}")
    return "\n".join(lines)


def prompt_hold_spool(respond: Callable[[str], None], where: str) -> None:
    """
    Pop a Mainsail/Fluidd dialog asking the user to hold a detected spool at the reader until the
    read completes.

    :param respond: Emits a raw gcode line, such as gcode.respond_raw
    :param where: Where the tag was detected (lane/slot label)
    """
    respond("// action:prompt_begin RFID Scan")
    respond(f"// action:prompt_text Tag detected on {where}, hold the spool at the reader until "
            f"the read completes…")
    respond("// action:prompt_show")


def dismiss_prompt(respond: Callable[[str], None]) -> None:
    """
    Close any open Mainsail/Fluidd action:prompt dialog.

    :param respond: Emits a raw gcode line, such as gcode.respond_raw
    """
    respond("// action:prompt_end")


#: What a read-out takes from the lane once it holds the tag's spool: slot_info key, lane attribute.
_LANE_SPOOL_FIELDS = (("display_name", "filament_name"), ("brand", "spool_vendor"),
                      ("material", "material"), ("extruder_temp", "extruder_temp"),
                      ("bed_temp", "bed_temp"), ("diameter", "filament_diameter"),
                      ("remaining_weight", "weight"), ("spool_id", "spool_id"))


def overlay_lane_spool(lane: AFCLane, slot_info: dict) -> dict:
    """
    Overlay the spool a lane holds onto a tag's slot_info, for a read-out.

    :param lane: The lane, holding the tag's Spoolman spool
    :param slot_info: The tag's decoded slot_info
    :return dict: slot_info with every value the lane has
    """
    info = dict(slot_info)
    for key, attribute in _LANE_SPOOL_FIELDS:
        value = getattr(lane, attribute, None)
        if value not in (None, ""):
            info[key] = value
    colors = lane.multi_color or [lane.color]
    if colors[0]:
        info["multi_color"] = colors
    return info


def rgb_array_to_hex(color_array: Any) -> str:
    """
    Convert an [r, g, b] array to '#rrggbb' hex string.

    :param color_array: An [r, g, b] list/tuple of ints
    :return str: '#rrggbb' hex string ('#000000' for invalid input)
    """
    if (isinstance(color_array, (list, tuple))
        and len(color_array) >= 3):
        r, g, b = int(color_array[0]), int(color_array[1]), int(color_array[2])
        return f"#{r:02x}{g:02x}{b:02x}"
    return "#000000"


def log_new_filament(logger: Any, prefix: str, filament: dict, brand: str, material: str,
                     color_hex: str, diameter: Any, ext_temp: Any, bed_temp: Any,
                     sku: str = "") -> None:
    """
    Log a detailed breakdown when a new filament is created in Spoolman.

    :param logger: Logger for the info message
    :param prefix: Log prefix, such as the unit's name
    :param filament: The created Spoolman filament dict
    :param brand: Vendor/brand name
    :param material: Material string
    :param color_hex: Single color hex (no '#')
    :param diameter: Filament diameter (mm)
    :param ext_temp: Nozzle temperature
    :param bed_temp: Bed temperature
    :param sku: Product SKU / article number
    """
    fid = filament.get("id", "?")
    parts = [f"{prefix}: created filament #{fid} in Spoolman:"]
    if brand:
        parts.append(f"  vendor: {brand}")
    if material:
        parts.append(f"  material: {material}")
    if color_hex:
        parts.append(f"  color: #{color_hex}")
    parts.append(f"  diameter: {diameter}mm")
    if ext_temp:
        parts.append(f"  nozzle temp: {ext_temp}°C")
    if bed_temp:
        parts.append(f"  bed temp: {bed_temp}°C")
    if sku:
        parts.append(f"  SKU: {sku}")
    logger.info("\n".join(parts))


def log_new_spool(logger: Any, prefix: str, spool: dict, weight: Any,
                  spool_weight: Optional[float] = None) -> None:
    """
    Log a detailed breakdown when a new spool is created in Spoolman.

    :param logger: Logger for the info message
    :param prefix: Log prefix, such as the unit's name
    :param spool: The created Spoolman spool dict
    :param weight: Net filament weight (g)
    :param spool_weight: Empty spool tare weight (g), if known
    """
    sid = spool.get("id", "?")
    parts = [f"{prefix}: created spool #{sid} in Spoolman:"]
    parts.append(f"  filament weight: {weight}g")
    if spool_weight:
        parts.append(f"  spool weight (tare): {spool_weight}g")
    parts.append(f"  remaining: {weight}g")
    logger.info("\n".join(parts))


def get_auto_spoolman_create(lane: Any, unit_default: bool = False) -> bool:
    """
    Check if auto Spoolman creation is enabled, unit then extruder fallback.

    :param lane: AFC lane whose unit/extruder are consulted
    :param unit_default: Value returned when neither unit nor extruder opts in
    :return bool: True if auto Spoolman create is enabled for the lane
    """
    unit = getattr(lane, 'unit_obj', None)
    if (unit is not None
        and getattr(unit, 'auto_spoolman_create', False)):
        return True
    extruder = getattr(lane, 'extruder_obj', None)
    if (extruder is not None
        and getattr(extruder, 'auto_spoolman_create', False)):
        return True
    return unit_default


def resolve_rfid_keys(printer: Printer, bambu_master_key: Optional[bytes] = None,
                      creality_key: Optional[bytes] = None,
                      creality_encryption_key: Optional[bytes] = None) -> Tuple:
    """
    Fill any decode key a reader did not set from the shared ``[AFC_rfid_keys]``.

    :param printer: the Klipper printer object (for looking up AFC_rfid_keys)
    :param bambu_master_key: reader's own Bambu key (bytes) or None
    :param creality_key: reader's own Creality key (bytes) or None
    :param creality_encryption_key: reader's own Creality enc key (bytes) or None
    :return tuple: (bambu, creality, creality_enc) as bytes/None after fallback
    """
    shared = printer.lookup_object("AFC_rfid_keys", None)
    if shared is None:
        return bambu_master_key, creality_key, creality_encryption_key
    return (bambu_master_key or getattr(shared, "bambu_master_key", None),
            creality_key or getattr(shared, "creality_key", None),
            creality_encryption_key
            or getattr(shared, "creality_encryption_key", None))


# Bambu tags read 0 for bed temp.
_DEFAULT_BED_TEMPS = {
    "pla": 60, "petg": 75, "pet": 70, "abs": 95, "asa": 95,
    "tpu": 40, "pc": 100, "pa": 80, "nylon": 80, "pva": 50,
    "hips": 95, "pp": 35, "pps": 100, "ppa": 100, "pctg": 70,
}


def default_bed_temp_for_material(material: Any) -> Optional[int]:
    """
    Best-effort default bed temp (C) for a material with none on the tag.

    :param material: Material string (any casing/separators)
    :return int: Bed temperature in C, or None for an unknown material
    """
    if not material:
        return None
    m = re.sub(r"[^a-z0-9]", "", str(material).lower())
    if not m:
        return None
    for key in sorted(_DEFAULT_BED_TEMPS, key=len, reverse=True):
        if m.startswith(key):
            return _DEFAULT_BED_TEMPS[key]
    return None


def apply_filament_defaults(lane: AFCLane, slot_info: dict,
                            color_converter: Optional[Callable] = None,
                            afc_defaults: Optional[dict] = None) -> None:
    """
    Apply RFID material/color/temps to a lane if not already set.

    :param lane: Lane to update
    :param slot_info: Dict with material, color_hex or color, extruder_temp, bed_temp
    :param color_converter: Optional callable to convert slot_info 'color' to a hex string
    :param afc_defaults: Optional dict with 'default_material_type', 'default_color' fallbacks
    """
    has_material = getattr(lane, "material", None) not in (None, "")
    has_color = getattr(lane, "color", None) not in (None, "", "#000000")
    has_extruder_temp = getattr(lane, "extruder_temp", None) is not None
    has_bed_temp = getattr(lane, "bed_temp", None) is not None

    rfid_material = slot_info.get("material", "") if slot_info else ""
    rfid_extruder_temp = slot_info.get("extruder_temp") if slot_info else None
    rfid_bed_temp = slot_info.get("bed_temp") if slot_info else None
    rfid_sub_type = slot_info.get("sub_type", "") if slot_info else ""

    if (rfid_material
        and rfid_material.lower() == "unknown"):
        rfid_material = ""

    color_hex = slot_info.get("color_hex", "") if slot_info else ""
    if (not color_hex
        and color_converter is not None):
        raw_color = slot_info.get("color", [0, 0, 0]) if slot_info else [0, 0, 0]
        if raw_color != [0, 0, 0]:
            color_hex = color_converter(raw_color)

    if (not has_material
        and rfid_material):
        lane.material = rfid_material
    if (not has_color
        and color_hex):
        lane.color = color_hex if color_hex.startswith("#") else f"#{color_hex}"
    if (not has_extruder_temp
        and rfid_extruder_temp):
        try:
            lane.extruder_temp = float(rfid_extruder_temp)
        except (TypeError, ValueError):
            pass
    if (not has_bed_temp
        and rfid_bed_temp):
        try:
            lane.bed_temp = float(rfid_bed_temp)
        except (TypeError, ValueError):
            pass
    # Bambu tags read 0 for bed temp, so fall back to the material default.
    if getattr(lane, "bed_temp", None) is None:
        _bed_default = default_bed_temp_for_material(
            getattr(lane, "material", None) or rfid_material)
        if _bed_default is not None:
            lane.bed_temp = float(_bed_default)
    # The tag's sub-type, so the U1 print config gets the real one.
    if rfid_sub_type:
        lane.sub_type = rfid_sub_type

    # Vendor and secondary colors only when unset.
    rfid_brand = slot_info.get("brand", "") if slot_info else ""
    if (rfid_brand
        and not getattr(lane, "spool_vendor", "")):
        lane.spool_vendor = rfid_brand
    colors = (slot_info.get("multi_color") or []) if slot_info else []
    multi = [c.lstrip("#") for c in colors if c]
    if (len(multi) > 1
        and not getattr(lane, "multi_color", None)):
        lane.multi_color = multi
        # The same kind the tag's Spoolman filament is written with.
        lane.color_mode = "coaxial" if multi_color_direction(slot_info) == "coaxial" else "gradient"
    rfid_density = slot_info.get("density") if slot_info else None
    if rfid_density:
        try:
            lane.filament_density = float(rfid_density)
        except (TypeError, ValueError):
            pass

    if afc_defaults is not None:
        if (not has_material
            and not getattr(lane, "material", None)):
            default_mat = afc_defaults.get("default_material_type")
            if default_mat:
                lane.material = default_mat
        if (not has_color
            and not getattr(lane, "color", None)):
            default_color = afc_defaults.get("default_color")
            if default_color:
                lane.color = default_color

    if not getattr(lane, "weight", 0):
        lane.weight = 1000


def _missing_filament_fields(filament: dict, slot_info: dict) -> dict:
    """
    Return the filament fields the tag can supply that are empty in Spoolman.

    :param filament: the existing Spoolman filament dict
    :param slot_info: the scanned tag's normalized info
    :return dict: {field: value} to PATCH (empty if nothing to fill)
    """
    updates = {}

    material = (slot_info.get("material") or "").strip()
    if (material
        and not (filament.get("material") or "").strip()):
        updates["material"] = material
        if not filament.get("density"):
            updates["density"] = density_for_material(material)

    tag_density = slot_info.get("density")
    if (tag_density
        and not filament.get("density")):
        updates["density"] = tag_density

    diameter = slot_info.get("diameter")
    if (diameter
        and not filament.get("diameter")):
        updates["diameter"] = diameter

    ext = slot_info.get("extruder_temp")
    if (ext
        and not filament.get("settings_extruder_temp")):
        updates["settings_extruder_temp"] = ext

    bed = slot_info.get("bed_temp")
    if (bed
        and not filament.get("settings_bed_temp")):
        updates["settings_bed_temp"] = bed

    sku = (slot_info.get("sku") or "").strip()
    if (sku
        and not (filament.get("article_number") or "").strip()):
        updates["article_number"] = sku

    # Only when the filament has no color: Spoolman accepts one kind, never both.
    has_color = ((filament.get("color_hex") or "").strip()
                 or (filament.get("multi_color_hexes") or "").strip())
    colors = [c.lstrip("#").lower()
              for c in (slot_info.get("multi_color") or []) if c]
    if (colors
        and not has_color):
        if len(colors) > 1:
            updates["multi_color_hexes"] = ",".join(colors)
            updates["multi_color_direction"] = multi_color_direction(slot_info)
        else:
            updates["color_hex"] = colors[0]

    return updates


class _DeferredLog:
    """
    A logger-shaped sink that records instead of emitting.
    """

    def __init__(self) -> None:
        """
        Buffer log calls until a logger is available.
        """
        self.entries: list = []

    def info(self, message: Any, console_only: bool = False) -> None:
        """
        Record an info entry for replay.

        :param message: log message
        :param console_only: AFC logger flag
        """
        self.entries.append(("info", message, {"console_only": console_only}))

    def warning(self, message: Any) -> None:
        """
        Record a warning entry for replay.

        :param message: log message
        """
        self.entries.append(("warning", message, {}))

    def debug(self, message: Any, only_debug: bool = False, traceback: Any = None) -> None:
        """
        Record a debug entry for replay.

        :param message: log message
        :param only_debug: AFC logger flag
        :param traceback: AFC logger traceback
        """
        self.entries.append(("debug", message, {"only_debug": only_debug, "traceback": traceback}))

    def error(self, message: Any, traceback: Any = None, stack_name: str = "") -> None:
        """
        Record an error entry for replay.

        :param message: log message
        :param traceback: AFC logger traceback
        :param stack_name: AFC logger flag
        """
        self.entries.append(("error", message, {"traceback": traceback, "stack_name": stack_name}))

    def replay(self, logger: Any) -> None:
        """
        Emit everything recorded, on the reactor.

        :param logger: AFC's logger
        """
        for level, message, options in self.entries:
            getattr(logger, level)(message, **options)
        self.entries = []


def replace_lane_filament(afc: Any, lane: AFCLane, slot_info: dict) -> None:
    """
    Give a lane the filament a decoded tag names, with nothing left of the spool it showed before.

    :param afc: AFC main object
    :param lane: the lane the tag was read on
    :param slot_info: decoded tag values
    """
    # Without a Spoolman spool the weight is AFC's own count of what is left, which no tag knows.
    weight = 0 if lane.spool_id else lane.weight
    afc.spool.clear_values(lane)
    lane.sub_type = ""
    lane.weight = weight
    apply_filament_defaults(
        lane, slot_info, afc_defaults={"default_material_type": afc.default_material_type})
    lane.send_lane_data()
    afc.spool.set_snapmaker_filament_params(lane)
    afc.save_vars()


def put_tag_on_lane(afc: Any, lane: AFCLane, slot_info: dict, logger: Any, prefix: str,
                    reactor: Any, on_done: Callable[[bool], None], decoded: bool = True,
                    allow_create: bool = False, *, gcmd: AFCGcmd) -> None:
    """
    Put a tag read on a lane on that lane: the tag's own values now, the spool Spoolman has for it
    once Spoolman answered.

    A decoded tag replaces all the lane showed. A tag that gave only its UID changes nothing until
    Spoolman names its spool.

    :param afc: AFC main object
    :param lane: the lane the tag was read on
    :param slot_info: decoded tag values
    :param logger: the AFC logger
    :param prefix: log prefix, e.g. "BT RFID"
    :param reactor: Klipper reactor
    :param on_done: called on the reactor once the lane is settled, with whether it now holds the
    tag's spool
    :param decoded: whether the tag gave its filament
    :param allow_create: create a spool in Spoolman for a tag it does not know
    :param gcmd: command context the read runs through
    """
    old_id = lane.spool_id
    if decoded:
        replace_lane_filament(afc, lane, slot_info)

        def _show_color(eventtime: float) -> None:
            """
            Show the new color on the lane's LED, apart from the read since an LED effect runs a
            macro that can wait for another command.

            :param eventtime: reactor time
            """
            if (lane.load_state
                and lane.unit in afc.units):
                lane.unit_obj.lane_loaded(lane, force=True, gcmd="callback")

        reactor.register_callback(_show_color)
    spool: Dict[str, Any] = {}

    def _settled() -> None:
        """
        Say when the lane lost its spool, and tell Spoolman what the toolhead now uses.
        """
        if (old_id
            and not lane.spool_id):
            logger.info(f"{prefix}: the tag on {lane.name} replaced spool #{old_id}. "
                        f"SET_SPOOL_ID LANE={lane.name} SPOOL_ID={old_id} puts it back.")
        if lane.name == afc.current:
            afc.spool.set_active_spool(lane.spool_id)
        on_done(bool(spool)
                and lane.spool_id == spool.get("id"))

    sync_rfid_to_spoolman(afc, lane, slot_info, logger, prefix, allow_create=allow_create,
                          reactor=reactor, on_done=_settled, replace=True, spool_out=spool,
                          gcmd=gcmd)


def _spoolman_prepare(afc: Any, lane: Any, slot_info: dict, set_next: bool,
                      replace: bool = False) -> Optional[dict]:
    """
    Do everything that reads or writes printer state, on the reactor.

    :param afc: AFC main object
    :param lane: the lane being assigned
    :param slot_info: decoded tag values
    :param set_next: stage as next spool rather than assigning the lane
    :param replace: go on for a lane that has a spool already
    :return dict: values for _spoolman_resolve, or None to stop here
    """
    if (afc.spoolman is None
        or afc.moonraker is None):
        return None
    if (not set_next
        and not replace
        and getattr(lane, "spool_id", None) not in (None, "", 0)):
        return None

    brand = slot_info.get("brand", "")
    material = slot_info.get("material", "")
    sub_type = slot_info.get("sub_type", "")
    color_hex = slot_info.get("color_hex", "") or None
    multi_color = slot_info.get("multi_color") or ([color_hex] if color_hex else [])
    scanned_colors = [c.lstrip("#").lower() for c in multi_color if c]
    is_multi = len(scanned_colors) > 1
    diameter = slot_info.get("diameter", 1.75)
    ext_temp = slot_info.get("extruder_temp")
    bed_temp = slot_info.get("bed_temp")
    if not bed_temp:
        # No bed temp on the tag.
        bed_temp = default_bed_temp_for_material(material)
        if bed_temp is not None:
            slot_info["bed_temp"] = bed_temp
    default_filament_weight = 1000
    try:
        tag_weight = float(slot_info.get("weight_g") or 0)
    except (TypeError, ValueError):
        tag_weight = 0.0
    net_weight = tag_weight if tag_weight > 0 else default_filament_weight
    sku = (slot_info.get("sku") or "").strip()
    density = slot_info.get("density") or density_for_material(material)

    return {
        "brand": brand, "material": material, "sub_type": sub_type,
        "color_hex": color_hex, "multi_color": multi_color,
        "scanned_colors": scanned_colors, "is_multi": is_multi,
        "diameter": diameter, "ext_temp": ext_temp, "bed_temp": bed_temp,
        "net_weight": net_weight, "sku": sku, "density": density,
    }


def _spoolman_resolve(afc: Any, prep: dict, slot_info: dict, logger: Any, prefix: str,
                      allow_create: bool,
                      create_option: str = "auto_spoolman_create") -> Optional[dict]:
    """
    Do every blocking Spoolman round trip.

    :param afc: AFC main object (for the cached client only)
    :param prep: the dict from _spoolman_prepare
    :param slot_info: decoded tag values (read only here)
    :param logger: real logger inline, _DeferredLog off-reactor
    :param prefix: log prefix, such as the unit's name
    :param allow_create: create an unseen UID's filament + spool
    :param create_option: the reader's option that turns allow_create on
    :return dict: {"spool_id": id, "desc": text, "spool": record}, or None if nothing to apply
    """
    brand = prep["brand"]
    material = prep["material"]
    sub_type = prep["sub_type"]
    color_hex = prep["color_hex"]
    scanned_colors = prep["scanned_colors"]
    is_multi = prep["is_multi"]
    diameter = prep["diameter"]
    ext_temp = prep["ext_temp"]
    bed_temp = prep["bed_temp"]
    net_weight = prep["net_weight"]
    sku = prep["sku"]
    density = prep["density"]

    moonraker = _cached_spoolman_client(afc)
    scanned_uid = _norm_uid(slot_info.get("uid"))

    # Spoolman unreachable.
    if not moonraker.reachable():
        logger.info(f"{prefix}: Spoolman unreachable, using the tag's own values on the "
                    f"lane (no Spoolman match this scan)")
        return

    # Another brand's multi-color spool: how its colors run, from SpoolmanDB if its tag doesn't say.
    if (is_multi
        and not slot_info.get("multi_color_direction")):
        direction = spoolmandb_multi_color_direction(moonraker, slot_info)
        if direction:
            slot_info = dict(slot_info, multi_color_direction=direction)

    try:
        # Match the roll (tray_uid) first when the tag carries one, so a reel with a tag on each
        # flange stays one record.
        scanned_tray = _norm_tray_uid(slot_info.get("tray_uid"))
        spool, by_tray, dupe_id = match_spool_for_tag(moonraker, scanned_uid, scanned_tray)
        if (dupe_id is not None
            and spool is not None):
            # One reel recorded twice, once per tag: fold the other record in.
            merged = merge_duplicate_spool(moonraker, spool, dupe_id, scanned_tray,
                                           logger, prefix)
            if merged is not None:
                spool = merged
        # Set once the roll id is settled on an existing record, so the create path below cannot
        # overwrite a refused conflict.
        tray_settled = False
        filament = (spool.get("filament") or None) if spool else None
        if spool is not None:
            logger.info(
                f"{prefix}: matched spool #{spool.get('id')} by "
                + (f"tray UID {scanned_tray}" if by_tray
                   else f"tag UID {scanned_uid}"))
            # Matched by the chip.
            if (scanned_tray
                and not by_tray):
                tray_settled = True
                try:
                    have = _spool_tray_uid(spool)
                    if not have:
                        moonraker.write_tray_uid(spool.get("id"), scanned_tray)
                    elif have != scanned_tray:
                        logger.warning(f"{prefix}: spool #{spool.get('id')} is recorded "
                                       f"against roll {have} but this tag says "
                                       f"{scanned_tray}, left alone; one of them is on "
                                       f"the wrong spool")
                except Exception as e:
                    log_fault(logger, f"{prefix}: recording the roll id on spool "
                                      f"#{spool.get('id')} failed ({e}); the tag on the "
                                      f"other side of this spool will not match it yet")

        if (spool is not None
            and filament is not None
            and filament.get("id") is not None):
            try:
                updates = _missing_filament_fields(filament, slot_info)
                if updates:
                    updated = moonraker.update_filament(filament["id"], updates)
                    if updated is not None:
                        logger.info(f"{prefix}: backfilled "
                                    f"{', '.join(sorted(updates))} on filament #{filament['id']}")
                    if isinstance(updated, dict):
                        filament = updated
            except Exception as e:
                logger.debug(f"{prefix}: filament backfill skipped: {e}",
                             traceback=traceback.format_exc())

        tag_filament = None
        if (spool is None
            and scanned_uid
            and _client_native_tags(moonraker)):
            # A tag linked to a filament names the filament, not one spool.
            tag_filament, fil_spools = filament_for_tag(moonraker, scanned_uid)
            if (tag_filament is not None
                and fil_spools):
                logger.info(f"{prefix}: tag UID {scanned_uid} identifies filament "
                            f"#{tag_filament.get('id')}, which has {len(fil_spools)} spools; "
                            f"pick this lane's spool by hand")
                return

        if spool is None:
            # Unmatched: create only when permitted and the tag has a UID to re-match on.
            if not (allow_create
                    and scanned_uid):
                ident = f"UID {scanned_uid}" if scanned_uid else "this tag (no UID)"
                logger.info(
                    f"{prefix}: no Spoolman spool matches {ident} and "
                    f"auto-create is {'ON' if allow_create else 'OFF'}"
                    + ("" if allow_create else
                       f" (set {create_option}: True in the tag reader's section to create "
                       f"one)"))
                return
            has_color = (bool(color_hex)
                         or (is_multi
                             and bool(scanned_colors)))
            if (tag_filament is None
                and (not material
                     or not has_color)):
                missing = ", ".join(
                    m for m, ok in (("material", bool(material)),
                                    ("color", has_color)) if not ok)
                logger.info(f"{prefix}: incomplete tag decode (missing {missing}), "
                            f"applied to the lane, not creating a Spoolman entry")
                return

            vendor_id = None
            if (brand
                and tag_filament is None):
                vendor = moonraker.get_or_create_vendor(brand)
                if vendor:
                    vendor_id = vendor.get("id")
            filament_name = build_filament_name(brand, material, sub_type)
            if not filament_name:
                filament_name = material or "Unknown"
            if tag_filament is not None:
                filament = tag_filament
                filament_name = filament.get("name") or filament_name
                logger.info(f"{prefix}: tag UID {scanned_uid} identifies filament "
                            f"#{filament.get('id')} ({filament_name}); new spool of it in "
                            f"Spoolman")
            else:
                filament = moonraker.find_filament(
                    vendor_id, filament_name, material or None,
                    color_hex=color_hex if not is_multi else None,
                    multi_color_hexes=scanned_colors if is_multi else None)
                if filament is not None:
                    logger.info(f"{prefix}: new spool of filament #{filament.get('id')} "
                                f"({filament_name}) in Spoolman")
                else:
                    filament = moonraker.create_filament(
                        name=filament_name,
                        vendor_id=vendor_id,
                        material=material or None,
                        density=density,
                        diameter=diameter,
                        color_hex=color_hex if not is_multi else None,
                        multi_color_hexes=scanned_colors if is_multi else None,
                        multi_color_direction=(multi_color_direction(slot_info)
                                               if is_multi else None),
                        settings_extruder_temp=ext_temp,
                        settings_bed_temp=bed_temp,
                        weight=net_weight,
                        article_number=sku or None,
                    )
                    if filament is None:
                        logger.warning(f"{prefix}: Spoolman create_filament FAILED for "
                                       f"'{filament_name}', check Spoolman/moonraker")
                        return
                    log_new_filament(logger, prefix, filament, brand, material, color_hex,
                                     diameter, ext_temp, bed_temp, sku)

            filament_id = (filament or {}).get("id")
            if filament_id is None:
                logger.warning(f"{prefix}: resolved filament has no id, aborting")
                return

            try:
                updates = _missing_filament_fields(filament, slot_info)
                if updates:
                    updated = moonraker.update_filament(filament_id, updates)
                    if updated is not None:
                        logger.info(f"{prefix}: backfilled {', '.join(sorted(updates))} "
                                    f"on filament #{filament_id}")
                    if isinstance(updated, dict):
                        filament = updated
            except Exception as e:
                logger.debug(f"{prefix}: filament backfill skipped: {e}",
                             traceback=traceback.format_exc())

            if sub_type:
                try:
                    updated = moonraker.write_filament_variant(
                        filament_id, sub_type, current_extra=(filament or {}).get("extra"))
                    # The drying write sends the whole extra dict, so it has to hold the variant.
                    if isinstance(updated, dict):
                        filament = updated
                except Exception as e:
                    logger.debug(f"{prefix}: filament variant write skipped: {e}",
                                 traceback=traceback.format_exc())

            drying_temp = slot_info.get("drying_temp")
            drying_time = slot_info.get("drying_time_h")
            if (drying_temp
                or drying_time):
                try:
                    moonraker.write_filament_drying(filament_id, drying_temp, drying_time,
                                                    current_extra=(filament or {}).get("extra"))
                except Exception as e:
                    logger.debug(f"{prefix}: filament drying write skipped: {e}",
                                 traceback=traceback.format_exc())

            # The tag's net weight seeds initial/remaining on creation only.
            spool = moonraker.create_spool(
                filament_id=filament_id,
                initial_weight=net_weight,
                remaining_weight=net_weight,
            )
            if spool is None:
                logger.warning(f"{prefix}: Spoolman create_spool FAILED for filament "
                               f"#{filament_id}, check Spoolman/moonraker")
                return
            log_new_spool(logger, prefix, spool, net_weight)

        spool_id = spool.get("id")

        # The UID re-matches this spool next time, so warn if stamping fails.
        try:
            mfg_date = slot_info.get("mfg_date")
            uid = slot_info.get("uid")
            if (mfg_date
                or uid):
                moonraker.write_spool_metadata(
                    spool_id, lot_nr=mfg_date, uid=uid,
                    tag_format=spoolman_tag_format(slot_info))
            if (scanned_tray
                and not by_tray
                and not tray_settled):
                moonraker.write_tray_uid(spool_id, scanned_tray)
        except Exception as e:
            log_fault(logger, f"{prefix}: stamping UID/lot on new spool #{spool_id} failed "
                              f"({e}), next scan of this tag may not re-match it")

        fil_name = (filament or {}).get("name", "")
        fil_color = ((filament or {}).get("color_hex") or "").strip().lstrip("#")
        remaining = spool.get("remaining_weight")
        remaining_str = f", {remaining:.0f}g left" if remaining else ""
        color_str = f", #{fil_color}" if fil_color else ""
        desc = f"'{fil_name}'{color_str}{remaining_str}"

        return {"spool_id": spool_id, "desc": desc, "spool": dict(spool, filament=filament or {})}

    except SpoolmanLookupError as e:
        # Taken for "no such spool", this would create a second record of a known reel.
        logger.warning(f"{prefix}: {e}, so the tag was not matched and no spool was created. "
                       f"Read the tag again once Spoolman answers.")
        return None
    except Exception as e:
        logger.error(f"{prefix} Spoolman sync failed: {e}", traceback=traceback.format_exc())
        return None


def _spoolman_apply(afc: Any, lane: Any, logger: Any, prefix: str, resolved: Optional[dict],
                    set_next: bool, done: Callable[[], None], gcmd: AFCGcmd) -> None:
    """
    Put the answer on the lane.

    :param afc: AFC main object
    :param lane: the lane being assigned
    :param logger: the AFC logger
    :param prefix: log prefix
    :param resolved: the dict from _spoolman_resolve, or None
    :param set_next: stage as next spool rather than assigning the lane
    :param done: called once, after the lane is populated where possible
    :param gcmd: command context the assignment is run through
    """
    if not resolved:
        done()
        return
    spool_id = resolved["spool_id"]
    desc = resolved["desc"]
    if set_next:
        afc.spool.next_spool_id = spool_id
        logger.info(f"{prefix}: spool #{spool_id} ({desc}) staged as next_spool_id")
        done()
        return

    def _applied() -> None:
        """
        Push lane data and log the assignment once applied.
        """
        lane.send_lane_data()
        # AFC refuses a spool with nothing left on it and says so itself.
        if lane.spool_id == spool_id:
            logger.info(f"{prefix}: spool #{spool_id} ({desc}) assigned to {lane.name}")
        done()

    afc.spool.set_spoolID(lane, spool_id, on_done=_applied, gcmd=gcmd)


def _report_lane_scan(afc: Any, lane: Any, slot_info: dict) -> None:
    """
    Report the tag a sync just resolved to Spoolman as a scan on its lane.

    :param afc: AFC main object (for the cached client)
    :param lane: the lane the tag was read on
    :param slot_info: decoded tag values (uid, tag_type)
    """
    report_tag_scan(_cached_spoolman_client(afc), getattr(lane, "name", ""), slot_info.get("uid"),
                    spoolman_tag_format(slot_info))


def sync_rfid_to_spoolman(afc: Any, lane: Any, slot_info: dict, logger: Any, prefix: str,
                          allow_create: bool = False, set_next: bool = False, reactor: Any = None,
                          on_done: Any = None, replace: bool = False,
                          spool_out: Optional[dict] = None,
                          create_option: str = "auto_spoolman_create", *, gcmd: AFCGcmd) -> None:
    """
    Sync an RFID tag to Spoolman, keyed on the tag UID.

    :param afc: AFC main object (needs .spoolman, .moonraker, .spool).
    :param lane: Lane to assign the spool to
    :param slot_info: Dict with uid, brand, material, color_hex, diameter, etc
    :param logger: Logger for info/error messages
    :param prefix: Log prefix, such as the unit's name
    :param allow_create: If True, create a new filament/spool for an unseen UID
    :param set_next: If True, stage as next_spool_id instead of assigning to lane, unless another
    spool was set for the next load before Spoolman answered
    :param reactor: Klipper reactor
    :param on_done: Called on the reactor once the lane has been assigned, on every path including
    early exits
    :param replace: Give the lane the tag's spool even when it has one, unless the lane was
    emptied, read again or given another spool before Spoolman answered
    :param spool_out: Filled with the Spoolman record of the tag's spool before on_done runs, left
    as it is when the tag gave none
    :param create_option: the reader's option that turns allow_create on, named in the log
    :param gcmd: command context an assignment made right here is run through
    """
    def _finish() -> None:
        """
        Run the caller's on_done callback; an error in it is logged.
        """
        if on_done is not None:
            try:
                on_done()
            except Exception as e:
                logger.error(f"{prefix}: finishing the tag read failed: {e}",
                             traceback=traceback.format_exc())

    def _lane_mark() -> Tuple[Any, int]:
        """
        Mark the lane's state, to see later whether it is still the one the tag was read for.

        :return tuple: changes whenever the lane is emptied, read again or given another spool
        """
        return lane.spool_id, afc.spool._lane_resets.get(lane.name, 0)

    prep = _spoolman_prepare(afc, lane, slot_info, set_next, replace)
    if prep is None:
        _finish()
        return
    client = _cached_spoolman_client(afc)
    mark = _lane_mark() if replace else None
    scan = 0
    if set_next:
        # A scan that matches nothing must not leave the spool of an earlier one staged.
        afc.spool.next_spool_id = None
        scan = client.next_spool_scans = client.next_spool_scans + 1

    def _land(resolved: Optional[dict], gcmd: AFCGcmd) -> None:
        """
        Put Spoolman's answer on the lane, on the reactor.

        :param resolved: the dict from _spoolman_resolve, or None
        :param gcmd: command context the assignment is run through
        """
        if (resolved
            and replace
            and _lane_mark() != mark
            and lane.spool_id != resolved["spool_id"]):
            logger.info(f"{prefix}: {lane.name} changed while Spoolman was asked, so spool "
                        f"#{resolved['spool_id']} was not put on it")
            resolved = None
        if (resolved
            and set_next
            and (client.next_spool_scans != scan
                 or afc.spool.next_spool_id is not None)):
            logger.info(f"{prefix}: another spool was scanned or set for the next load while "
                        f"Spoolman was asked, so spool #{resolved['spool_id']} was not staged")
            resolved = None
        if (resolved
            and spool_out is not None):
            spool_out.update(resolved["spool"])
        _spoolman_apply(afc, lane, logger, prefix, resolved, set_next, _finish, gcmd)

    queue = getattr(getattr(afc, "moonraker", None), "_write_queue", None)
    if (reactor is None
        or queue is None):
        resolved = _spoolman_resolve(afc, prep, slot_info, logger, prefix, allow_create,
                                     create_option)
        _report_lane_scan(afc, lane, slot_info)
        _land(resolved, gcmd)
        return

    deferred = _DeferredLog()

    def _off_reactor() -> None:
        """
        Resolve against Spoolman on moonraker's writer thread.
        """
        try:
            # The client logs a failed request itself.
            with client.logging_to(deferred):
                resolved = _spoolman_resolve(afc, prep, slot_info, deferred, prefix, allow_create,
                                             create_option)
            _report_lane_scan(afc, lane, slot_info)
        except Exception as e:                       # never kill that thread
            resolved = None
            deferred.error(f"{prefix} Spoolman sync failed: {e}",
                           traceback=traceback.format_exc())

        def _back(_eventtime: float) -> None:
            """
            Reactor callback: replay deferred logs and apply the Spoolman result.

            :param _eventtime: reactor event time
            """
            deferred.replay(logger)
            _land(resolved, "callback")

        reactor.register_async_callback(_back)

    queue.put_nowait((_off_reactor, ()))


class AFCUnitRFID:
    """
    Mixin base for per-unit RFID adapters (ACE2, ViViD, and future units).
    """

    def _map(self, tag: dict) -> dict:
        """
        Map a read_tag() result to AFC's shared slot_info shape.

        :param tag: raw tag dict from read_tag
        :return dict: AFC slot_info
        """
        return map_tag_to_slot_info(tag)

    def _homing_available(self, lane: Any) -> bool:
        """
        Whether AFC's own homing moves can be used on this lane.

        :param lane: the AFC lane
        :return bool: True when move_to, the endstop and AFC's homing setting are all present
        """
        return (callable(getattr(lane, "move_to", None))
                and getattr(lane, "load_es", None) is not None
                and bool(getattr(self.afc, "homing_enabled", False)))

    def _seated(self, lane: Any) -> bool:
        """
        Whether filament still covers the lane's load switch.

        Prefers the raw reading: the debounced one can lag a switch that has just released, and
        this decides whether it is safe to keep retracting.

        :param lane: the AFC lane
        :return bool: True while the load switch reads filament
        """
        raw = getattr(lane, "raw_load_state", None)
        if raw is not None:
            return bool(raw)
        return bool(getattr(lane, "load_state", False))

    def _resolve_auto_create(self, lane: Any) -> bool:
        """
        Resolve whether Spoolman auto-create is allowed for this lane: the lane/unit/extruder
        setting wins, falling back to the unit default.

        :param lane: AFC lane to resolve the auto-create setting for
        :return bool: True if Spoolman auto-create is allowed for the lane
        """
        return get_auto_spoolman_create(lane, self.auto_create)

    def record_tag_read(self, key: Any, slot_info: Optional[dict] = None, decoded: bool = True,
                        uid: str = "", tag_type: str = "") -> dict:
        """
        Store the uniform per-slot/lane "last read" record for ``get_status``.

        :param key: Lane name or slot label the read belongs to
        :param slot_info: The decoded slot_info (None for a failed decode)
        :param decoded: Whether the tag payload was decoded
        :param uid: UID of the tag for a failed decode (slot_info wins)
        :param tag_type: Tag type for a failed decode (slot_info wins)
        :return dict: The stored record
        """
        if not hasattr(self, "_tag_reads"):
            self._tag_reads: Dict[str, dict] = {}
        rec = make_tag_record(slot_info, time.time(), decoded=decoded, uid=uid, tag_type=tag_type)
        self._tag_reads[str(key)] = rec
        return rec

    def last_reads_status(self) -> Dict[str, dict]:
        """
        Return the per-slot/lane last-read records for ``get_status``.

        :return dict: {lane_or_slot: record} (empty before the first read)
        """
        return dict(getattr(self, "_tag_reads", {}) or {})

    def undecoded_hint(self, key: Any, max_age: float = 10.0) -> str:
        """
        Describe a tag seen but not decoded on the latest read of ``key``.

        :param key: Lane name or slot label the read belongs to
        :param max_age: Maximum record age (s) to still report
        :return str: A hint like " (saw tag UID x, MifareClassic1k, no decoder/key matched)", or ""
        """
        rec = self.last_reads_status().get(str(key)) or {}
        if (rec.get("decoded")
            or not rec.get("uid")):
            return ""
        if time.time() - rec.get("scan_time", 0) > max_age:
            return ""
        hint = f" (saw tag UID {rec['uid']}"
        if rec.get("tag_type"):
            hint += f", {rec['tag_type']}"
        return hint + ", no decoder/key matched)"

    def _next_spool_stays(self, lane: AFCLane, spool_id: Optional[int]) -> bool:
        """
        Whether a load has its spool already, set by SET_NEXT_SPOOL_ID or a spool scanner, so the
        tag read while loading must not put another one on the lane.

        :param lane: the lane being loaded
        :param spool_id: the spool set for this load, None when none is
        :return bool: True when the lane keeps that spool
        """
        if (spool_id is None
            or self.afc.spoolman is None):
            return False
        self.logger.info(f"{self.log_prefix}: {lane.name} keeps spool #{spool_id}, which was set "
                         f"for this load")
        return True

    def apply_to_lane(self, lane: AFCLane, tag: dict, gcmd: AFCGcmd, keep: bool = False) -> dict:
        """
        Put a read tag on its lane (shared AFC_RFID path). The spool Spoolman has for the tag and
        the console read-out follow once Spoolman answered.

        :param lane: AFC lane the tag was read for
        :param tag: Raw hardware tag read to decode into slot_info
        :param gcmd: command context the read runs through
        :param keep: the lane keeps the spool it has, and the tag only fills in what that lacks
        :return dict: The decoded slot_info dict
        """
        slot_info = self._map(tag)
        decoded = bool(tag.get("filament"))
        self.record_tag_read(lane.name, slot_info, decoded=decoded)
        if keep:
            apply_filament_defaults(lane, slot_info)
            self._console_read_out(lane, slot_info)
            return slot_info
        put_tag_on_lane(self.afc, lane, slot_info, self.logger, self.log_prefix, self.reactor,
                        lambda matched: self._console_read_out(lane, slot_info, matched),
                        decoded=decoded, allow_create=self._resolve_auto_create(lane), gcmd=gcmd)
        return slot_info

    def _console_read_out(self, lane: AFCLane, slot_info: dict, matched: bool = False) -> None:
        """
        Print the decoded tag to the console.

        :param lane: AFC lane the tag was read for
        :param slot_info: The tag's decoded slot_info
        :param matched: the lane holds the tag's Spoolman spool, so its values are printed
        """
        try:
            info = overlay_lane_spool(lane, slot_info) if matched else slot_info
            summary = format_tag_summary(info, f"{self.log_prefix}: read spool on {lane.name}")
            if "\n" in summary:
                self.gcode.respond_info(summary)
        except Exception as e:
            self.logger.debug(f"{self.log_prefix} console read-out skipped: {e}",
                              traceback=traceback.format_exc())
