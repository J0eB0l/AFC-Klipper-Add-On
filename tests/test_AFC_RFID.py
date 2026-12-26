"""Unit tests for extras/AFC_RFID.py."""

from __future__ import annotations

import copy
import json
import threading
import time
from types import SimpleNamespace
from typing import Any, Callable, Dict, List, Optional, Tuple
from urllib.parse import quote

import pytest

from extras.AFC_ACE2_rfid import AFC_ACE2_RFID
from extras import AFC_RFID as AFC_RFID
from extras.AFC_RFID import (
    _cached_spoolman_client,
    _card_uids,
    _decode_extra,
    _missing_filament_fields,
    _norm_tray_uid,
    _norm_uid,
    _report_lane_scan,
    _spool_tag_uids,
    _spool_uids,
    apply_filament_defaults,
    BAMBU_MULTI_COLORS,
    bambu_multi_color,
    bed_temp_for_material,
    build_filament_name,
    default_bed_temp_for_material,
    density_for_material,
    dismiss_prompt,
    format_tag_summary,
    get_auto_spoolman_create,
    log_fault,
    log_new_filament,
    log_new_spool,
    make_tag_record,
    map_tag_to_slot_info,
    match_spool_for_tag,
    merge_duplicate_spool,
    multi_color_direction,
    overlay_lane_spool,
    prompt_hold_spool,
    put_tag_on_lane,
    replace_lane_filament,
    report_tag_scan,
    resolve_rfid_keys,
    rgb_array_to_hex,
    scan_reader,
    SpoolmanClient,
    spoolmandb_multi_color_direction,
    SpoolmanLookupError,
    sync_rfid_to_spoolman,
)
from extras.AFC_lane import AFCLane
from extras.AFC_rfid_keys import AFC_rfid_keys
from tests.conftest import MockGCodeCommand
from tests.ace_helpers import (
    AceConfig,
    AceLogger,
    AcePrinter,
    Hook,
    make_ace2_unit,
    Recorder,
    set_lane_state,
)
from tests.ace2_rfid_helpers import (
    make_ace2_rfid,
)
from tests.bambu_helpers import (
    BambuLogger,
    fault_lines,
)
from tests.rfid_helpers import (
    RfidSpoolmanMoonraker,
    use_afc_spool,
)


def rfid_traced(logger: AceLogger) -> List[str]:
    """
    :param logger: the logger under test
    :return list: the lines logged with a traceback
    """
    return [message for _level, message, options in logger.calls
            if (options.get("traceback") or "").startswith("Traceback")]


def rfid_spoolman_client(routes: Optional[Dict[Tuple[str, str], Any]] = None
                         ) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
    """
    Build a real SpoolmanClient around an RfidSpoolmanMoonraker.

    :param routes: the moonraker's Spoolman answers
    :return tuple: (client, moonraker)
    """
    moonraker = RfidSpoolmanMoonraker(routes)
    return SpoolmanClient(moonraker), moonraker


def rfid_lane(name: str = "lane1") -> AFCLane:
    """
    Build a real AFCLane on an ACE 2 unit, through the ACE builders.

    :param name: lane name
    :return AFCLane: the connected lane, fresh from its __init__
    """
    unit = make_ace2_unit(lanes=[name])
    return unit.printer.afc.lanes[name]


def rfid_reader(lane_name: str = "lane1") -> Tuple[AFC_ACE2_RFID, AFCLane]:
    """
    Build a real AFC_ACE2_RFID, the AFCUnitRFID production subclass, bound to
    an ACE 2 unit with one lane. Its afc, logger and gcode are the printer's,
    and afc.spool is the real AFC_spool.

    :param lane_name: the unit's lane
    :return tuple: (reader, lane)
    """
    unit = make_ace2_unit(lanes=[lane_name])
    use_afc_spool(unit.printer)
    reader = make_ace2_rfid(ace2=unit)
    return reader, unit.printer.afc.lanes[lane_name]


@pytest.fixture
def rfid_wall_clock(monkeypatch: pytest.MonkeyPatch) -> List[float]:
    """
    Hold time.time at a settable wall-clock value.

    :param monkeypatch: pytest monkeypatch
    :return list: one-element list holding the current time, 1000.0 to start
    """
    now = [1000.0]
    monkeypatch.setattr(time, "time", lambda: now[0])
    return now


class TestSpoolmanClientInit:
    def test_wraps_moonraker_with_nothing_learned(self):
        client, moonraker = rfid_spoolman_client()
        assert client._mr is moonraker
        assert client.host == "http://moonraker:7125/"
        assert client.logger is moonraker.logger
        assert (client._known_fields, client.next_spool_scans) == (set(), 0)
        assert (client.native_tags, client.external_search, client._version_asked_at) == (
            None, None, None)
        assert (client._last_scans, client._external_cache) == ({}, {})
        assert client._external_failed_at is None
        assert moonraker.calls == []


class TestSpoolmanClientLearnNativeFromInfo:
    def test_a_0_27_server_links_tags_and_searches(self):
        client, _ = rfid_spoolman_client()
        client._learn_native_from_info({"version": "0.27.0"})
        assert (client.external_search, client.native_tags) == (True, True)

    def test_a_0_26_server_searches_but_does_not_link(self):
        client, _ = rfid_spoolman_client()
        client._learn_native_from_info({"version": "0.26.3"})
        assert (client.external_search, client.native_tags) == (True, False)

    def test_a_known_native_answer_is_kept(self):
        client, _ = rfid_spoolman_client()
        client.native_tags = False
        client._learn_native_from_info({"version": "0.27.0"})
        assert (client.external_search, client.native_tags) == (True, False)

    def test_an_unreadable_version_learns_nothing(self):
        client, _ = rfid_spoolman_client()
        client._learn_native_from_info({"version": "dev"})
        client._learn_native_from_info({})
        assert (client.external_search, client.native_tags) == (None, None)

    def test_an_answer_that_is_not_a_map_learns_nothing(self):
        client, _ = rfid_spoolman_client()
        client._learn_native_from_info(["0.27.0"])
        client._learn_native_from_info(None)
        assert (client.external_search, client.native_tags) == (None, None)


class TestSpoolmanClientExternalFilaments:
    PATH = "/v1/external/filament/search?query=Snapmaker%20PLA&limit=100"

    def test_searches_once_and_caches_the_answer(self):
        found = [{"id": "snapmaker_pla"}]
        client, moonraker = rfid_spoolman_client({("GET", self.PATH): found})
        assert client.external_filaments("Snapmaker PLA") == found
        assert client.external_filaments("Snapmaker PLA") == found
        assert moonraker.calls == [("GET", self.PATH, None, False)]
        assert client._external_cache == {"Snapmaker PLA": found}

    def test_an_answer_that_is_not_a_list_caches_as_empty(self):
        client, moonraker = rfid_spoolman_client({("GET", self.PATH): {"detail": "x"}})
        assert client.external_filaments("Snapmaker PLA") == []
        assert client._external_cache == {"Snapmaker PLA": []}

    def test_an_older_server_is_not_asked(self):
        client, moonraker = rfid_spoolman_client({("GET", self.PATH): [{"id": 1}]})
        client.external_search = False
        assert client.external_filaments("Snapmaker PLA") == []
        assert moonraker.calls == []

    def test_a_failed_search_waits_before_asking_again(self, monkeypatch):
        clock = [100.0]
        monkeypatch.setattr(time, "monotonic", lambda: clock[0])
        client, moonraker = rfid_spoolman_client()
        assert client.external_filaments("Snapmaker PLA") == []
        assert client._external_failed_at == 100.0
        assert client._external_cache == {}
        clock[0] += 599.0
        assert client.external_filaments("Snapmaker PLA") == []
        assert len(moonraker.calls) == 1
        clock[0] += 1.0
        moonraker.routes[("GET", self.PATH)] = [{"id": 2}]
        assert client.external_filaments("Snapmaker PLA") == [{"id": 2}]
        assert len(moonraker.calls) == 2


class TestSpoolmanClientTagHolderRecord:
    SPOOLS = "/v1/spool?tag=CCDD&allow_archived=true"

    def test_a_spool_holds_it(self):
        spool = {"id": 5, "archived": True, "tags": [{"uid": "CCDD"}]}
        client, moonraker = rfid_spoolman_client({("GET", self.SPOOLS): [spool]})
        assert client.tag_holder_record("CCDD") == ("spool", spool)
        assert moonraker.calls == [("GET", self.SPOOLS, None, False)]

    def test_a_filament_holds_it(self):
        filament = {"id": 7, "tags": [{"uid": "CCDD"}]}
        client, _ = rfid_spoolman_client({("GET", self.SPOOLS): [],
                                          ("GET", "/v1/filament?tag=CCDD"): [filament]})
        assert client.tag_holder_record("CCDD") == ("filament", filament)

    def test_a_free_tag_has_no_holder(self):
        client, _ = rfid_spoolman_client({("GET", self.SPOOLS): [],
                                          ("GET", "/v1/filament?tag=CCDD"): []})
        assert client.tag_holder_record("CCDD") is None


class TestSpoolmanClientFindFilament:
    BASE = "/v1/filament?vendor.id=3&name=Basic%20PLA"

    def test_needs_a_vendor_and_a_name(self):
        client, moonraker = rfid_spoolman_client()
        assert client.find_filament(None, "Basic PLA", color_hex="FF0000") is None
        assert client.find_filament(3, "", color_hex="FF0000") is None
        assert moonraker.calls == []

    def test_matches_name_material_and_color(self):
        match = {"id": 9, "name": " basic pla ", "material": "pla", "color_hex": "#ff0000"}
        client, moonraker = rfid_spoolman_client({("GET", self.BASE + "&material=PLA"): [
            {"id": 7, "name": "Other", "material": "PLA", "color_hex": "FF0000"},
            {"id": 8, "name": "Basic PLA", "material": "PETG", "color_hex": "FF0000"},
            {"id": 6, "name": "Basic PLA", "material": "PLA", "color_hex": "00FF00"},
            match]})
        assert client.find_filament(3, "Basic PLA", "PLA", "FF0000") == match
        assert moonraker.calls == [("GET", self.BASE + "&material=PLA", None, False)]

    def test_without_a_material_any_material_matches(self):
        match = {"id": 8, "name": "Basic PLA", "material": "PETG", "color_hex": "FF0000"}
        client, moonraker = rfid_spoolman_client({("GET", self.BASE): [match]})
        assert client.find_filament(3, "Basic PLA", color_hex="FF0000") == match
        assert moonraker.calls == [("GET", self.BASE, None, False)]

    def test_multi_color_hexes_win_over_the_single_color(self):
        match = {"id": 4, "name": "Basic PLA", "multi_color_hexes": "FF0000,00FF00",
                 "color_hex": "FFFFFF"}
        client, _ = rfid_spoolman_client({("GET", self.BASE): [match]})
        assert client.find_filament(3, "Basic PLA", color_hex="FFFFFF",
                                    multi_color_hexes=["#ff0000", " 00ff00", ""]) == match
        assert client.find_filament(3, "Basic PLA", color_hex="FFFFFF") is None

    def test_no_color_to_match_finds_nothing(self):
        client, _ = rfid_spoolman_client({("GET", self.BASE): [
            {"id": 4, "name": "Basic PLA", "color_hex": None}]})
        assert client.find_filament(3, "Basic PLA") is None

    def test_a_failed_lookup_is_an_error(self):
        client, _ = rfid_spoolman_client()
        with pytest.raises(SpoolmanLookupError) as raised:
            client.find_filament(3, "Basic PLA", color_hex="FF0000")
        assert str(raised.value) == "Spoolman did not send its filament list"


class TestSpoolmanClientSetRemainingWeight:
    PATCH = ("PATCH", "/v1/spool/4")

    def _client(self, spool: Any) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        return rfid_spoolman_client({("GET", "/v1/spool/4"): spool,
                                     self.PATCH: lambda body: {"id": 4, **body}})

    def test_used_weight_is_initial_less_remaining(self):
        client, moonraker = self._client({"id": 4, "initial_weight": 1000})
        assert client.set_remaining_weight(4, 412.3) == {"id": 4, "used_weight": 587.7}
        assert moonraker.sent(*self.PATCH) == [{"used_weight": 587.7}]

    def test_the_filaments_weight_stands_in_for_an_unset_initial(self):
        client, moonraker = self._client({"id": 4, "initial_weight": 0,
                                          "filament": {"weight": "750"}})
        client.set_remaining_weight(4, 800)
        assert moonraker.sent(*self.PATCH) == [{"used_weight": 0.0}]

    def test_no_weight_known_writes_nothing(self):
        client, moonraker = self._client({"id": 4, "filament": {}})
        assert client.set_remaining_weight(4, 100) is None
        assert moonraker.sent(*self.PATCH) == []

    def test_a_weight_that_is_not_a_number_writes_nothing(self):
        client, moonraker = self._client({"id": 4, "initial_weight": "heavy"})
        assert client.set_remaining_weight(4, 100) is None
        assert moonraker.sent(*self.PATCH) == []

    def test_a_missing_spool_writes_nothing(self):
        client, moonraker = self._client(None)
        assert client.set_remaining_weight(4, 100) is None
        assert moonraker.sent(*self.PATCH) == []

    def test_no_spool_or_no_grams_asks_nothing(self):
        client, moonraker = self._client({"id": 4, "initial_weight": 1000})
        for spool_id, grams in ((None, 1.0), ("", 1.0), (0, 1.0), (4, None), (4, -1.0)):
            assert client.set_remaining_weight(spool_id, grams) is None
        assert moonraker.calls == []


class TestSpoolmanClientMigrateCardUids:
    def test_links_each_legacy_uid_and_clears_the_field(self):
        client, moonraker = rfid_spoolman_client()
        linked: List[Tuple[Any, str]] = []
        client.ensure_tag_linked = lambda sid, spool, uid: linked.append((sid, uid)) or True
        spool = {"id": 4, "tags": [{"uid": "BB22"}], "extra": {"card_uids": '"CC33,AA11,BB22"'}}
        assert client._migrate_card_uids(4, spool, done="CC33") == {"card_uids": '""'}
        assert linked == [(4, "AA11")]

    def test_no_legacy_uids_is_none(self):
        client, _ = rfid_spoolman_client()
        assert client._migrate_card_uids(4, {"id": 4, "extra": {}}) is None


class TestSpoolmanClientGetResults:
    def test_delegates_to_moonraker(self):
        client, moonraker = rfid_spoolman_client()
        moonraker.fetch_result = "R"
        assert client._get_results("http://x", print_error=False) == "R"
        assert moonraker.fetches == [("http://x", False)]
        assert moonraker.calls == []
        assert moonraker.logger.messages == []


class TestSpoolmanClientSpoolmanProxy:
    _URL = "http://moonraker:7125/server/spoolman/proxy"

    def test_get_none_result_does_not_log(self):
        client, moonraker = rfid_spoolman_client()
        assert client._spoolman_proxy("GET", "/v1/info") is None
        assert moonraker.requests == [
            (self._URL, "application/json",
             {"request_method": "GET", "path": "/v1/info"})]
        assert moonraker.calls == [("GET", "/v1/info", None, True)]
        assert moonraker.logger.messages == []

    def test_non_get_none_result_logs_decoded_body(self):
        client, moonraker = rfid_spoolman_client()
        assert client._spoolman_proxy("POST", "/v1/x", body='{"a": 1}') is None
        # The JSON string goes upstream as an object, so moonraker sets the type.
        assert moonraker.requests == [
            (self._URL, "application/json",
             {"request_method": "POST", "path": "/v1/x", "body": {"a": 1}})]
        assert moonraker.logger.messages == [
            ("error", 'Spoolman POST /v1/x failed; request body: {"a": 1}')]

    def test_a_quiet_write_failure_does_not_log(self):
        client, moonraker = rfid_spoolman_client()
        assert client._spoolman_proxy("POST", "/v1/x", body={"a": 1},
                                      log_failure=False) is None
        assert moonraker.calls == [("POST", "/v1/x", {"a": 1}, True)]
        assert moonraker.logger.messages == []

    def test_invalid_json_string_body_kept_as_string(self):
        client, moonraker = rfid_spoolman_client()
        assert client._spoolman_proxy("POST", "/v1/x", body="nothex") is None
        assert moonraker.calls == [("POST", "/v1/x", "nothex", True)]
        assert moonraker.logger.messages == [
            ("error", 'Spoolman POST /v1/x failed; request body: "nothex"')]

    def test_none_body_reports_none(self):
        client, moonraker = rfid_spoolman_client()
        assert client._spoolman_proxy("PATCH", "/v1/x") is None
        assert moonraker.requests == [
            (self._URL, "application/json",
             {"request_method": "PATCH", "path": "/v1/x"})]
        assert moonraker.logger.messages == [
            ("error", "Spoolman PATCH /v1/x failed; request body: (none)")]

    def test_success_dict_body_returns_result_no_log(self):
        client, moonraker = rfid_spoolman_client({("POST", "/v1/x"): {"ok": 1}})
        assert client._spoolman_proxy("POST", "/v1/x", body={"a": 1},
                                      print_error=False) == {"ok": 1}
        assert moonraker.calls == [("POST", "/v1/x", {"a": 1}, False)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientLoggingTo:
    def test_this_thread_logs_to_the_sink_for_the_block_only(self):
        client, moonraker = rfid_spoolman_client()
        sink = AceLogger()
        with client.logging_to(sink):
            assert client._spoolman_proxy("PATCH", "/v1/a") is None
        assert client._spoolman_proxy("PATCH", "/v1/b") is None
        assert sink.messages == [
            ("error", "Spoolman PATCH /v1/a failed; request body: (none)")]
        assert moonraker.logger.messages == [
            ("error", "Spoolman PATCH /v1/b failed; request body: (none)")]

    def test_another_thread_keeps_the_real_logger(self):
        client, moonraker = rfid_spoolman_client()
        sink = AceLogger()
        with client.logging_to(sink):
            other = threading.Thread(
                target=lambda: client._spoolman_proxy("POST", "/v1/c"))
            other.start()
            other.join()
        assert sink.messages == []
        assert moonraker.logger.messages == [
            ("error", "Spoolman POST /v1/c failed; request body: (none)")]

    def test_nested_blocks_restore_the_outer_sink(self):
        client, moonraker = rfid_spoolman_client()
        outer, inner = AceLogger(), AceLogger()
        with client.logging_to(outer):
            with client.logging_to(inner):
                client._spoolman_proxy("PATCH", "/v1/in")
            client._spoolman_proxy("PATCH", "/v1/out")
        assert inner.messages == [
            ("error", "Spoolman PATCH /v1/in failed; request body: (none)")]
        assert outer.messages == [
            ("error", "Spoolman PATCH /v1/out failed; request body: (none)")]
        assert moonraker.logger.messages == []


class TestLogFault:
    def test_the_warning_is_followed_by_the_line_with_the_traceback(self):
        logger = BambuLogger()
        try:
            raise RuntimeError("boom")
        except RuntimeError as e:
            log_fault(logger, f"TEST: {e}")
        assert logger.messages == fault_lines("TEST: boom")
        (message, trace), = logger.tracebacks
        assert message == "TEST: boom"
        assert trace.startswith("Traceback")
        assert trace.endswith("RuntimeError: boom\n")


class TestSpoolmanClientReachable:
    def test_true_when_info_returns(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/info"): {"version": "1"}})
        assert client.reachable() is True
        assert moonraker.calls == [("GET", "/v1/info", None, False)]
        assert moonraker.logger.messages == []

    def test_false_when_info_none(self):
        client, moonraker = rfid_spoolman_client()
        assert client.reachable() is False
        assert moonraker.calls == [("GET", "/v1/info", None, False)]
        assert moonraker.logger.messages == []

    @pytest.mark.parametrize("version, search", [
        ("0.25.1", False), ("0.26.0", True), ("0.27.1", True), ("dev", None)])
    def test_the_version_says_whether_spoolmandb_can_be_searched(self, version, search):
        client, _ = rfid_spoolman_client({("GET", "/v1/info"): {"version": version}})
        # A spool record already said how tags link; the version still answers search.
        client._learn_native_tags({"id": 1})
        assert client.reachable() is True
        assert (client.external_search, client.native_tags) == (search, False)


class TestSpoolmanClientLookup:
    def test_an_empty_list_is_an_answer(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool"): []})
        assert client._lookup("/v1/spool", "spool list") == []
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]

    @pytest.mark.parametrize("answer", [None, {"detail": "x"}])
    def test_anything_else_is_an_error(self, answer):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool"): answer})
        with pytest.raises(SpoolmanLookupError) as raised:
            client._lookup("/v1/spool", "spool list")
        assert str(raised.value) == "Spoolman did not send its spool list"
        assert moonraker.logger.messages == []


class TestSpoolmanClientSearchSpools:
    def test_no_filter_returns_list(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool"): [{"id": 1}]})
        assert client.search_spools() == [{"id": 1}]
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]
        assert moonraker.logger.messages == []

    def test_filter_by_filament_id(self):
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool?filament.id=5"): [{"id": 2}]})
        assert client.search_spools(filament_id=5) == [{"id": 2}]
        assert moonraker.calls == [("GET", "/v1/spool?filament.id=5", None, False)]
        assert moonraker.logger.messages == []

    def test_a_failed_lookup_is_an_error(self):
        client, moonraker = rfid_spoolman_client()
        with pytest.raises(SpoolmanLookupError) as raised:
            client.search_spools()
        assert str(raised.value) == "Spoolman did not send its spool list"
        assert client.native_tags is None
        assert moonraker.logger.messages == []

    def test_a_spool_with_tags_means_native_tags(self):
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool"): [{"id": 1, "tags": []}]})
        assert client.search_spools() == [{"id": 1, "tags": []}]
        assert client.native_tags is True
        assert moonraker.logger.messages == []

    def test_a_spool_without_tags_means_an_older_server(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool"): [{"id": 1}]})
        assert client.search_spools() == [{"id": 1}]
        assert client.native_tags is False
        assert moonraker.logger.messages == []

    def test_an_empty_listing_teaches_nothing(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool"): []})
        assert client.search_spools() == []
        assert client.native_tags is None
        assert moonraker.logger.messages == []


class TestSpoolmanClientLearnNativeTags:
    def test_tags_key_sets_true(self):
        client, moonraker = rfid_spoolman_client()
        client._learn_native_tags({"id": 1, "tags": []})
        assert client.native_tags is True
        assert moonraker.calls == []

    def test_no_tags_key_sets_false(self):
        client, moonraker = rfid_spoolman_client()
        client.native_tags = True
        client._learn_native_tags({"id": 1})
        assert client.native_tags is False
        assert moonraker.calls == []

    def test_no_record_leaves_it_unchanged(self):
        client, moonraker = rfid_spoolman_client()
        client.native_tags = True
        client._learn_native_tags(None)
        assert client.native_tags is True
        assert moonraker.calls == []


class TestSpoolmanClientSpoolsByTag:
    # Blank, a reader's serial and half a byte.
    @pytest.mark.parametrize("uid", [" : ", "S0395MB251230046650C3", "ABC"])
    def test_a_uid_spoolman_does_not_take_is_on_no_spool(self, uid):
        client, moonraker = rfid_spoolman_client()
        assert client.spools_by_tag(uid) == []
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_keeps_only_spools_that_hold_the_tag(self):
        # An older server ignores ?tag= and lists every spool.
        holder = {"id": 5, "tags": [{"uid": "ccdd"}]}
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool?tag=CCDD"): [holder, {"id": 6}]})
        assert client.spools_by_tag("cc:dd") == [holder]
        assert moonraker.calls == [("GET", "/v1/spool?tag=CCDD", None, False)]
        assert moonraker.logger.messages == []

    def test_a_failed_lookup_is_an_error(self):
        client, moonraker = rfid_spoolman_client()
        with pytest.raises(SpoolmanLookupError) as raised:
            client.spools_by_tag("CCDD")
        assert str(raised.value) == "Spoolman did not send its spool list"
        assert moonraker.calls == [("GET", "/v1/spool?tag=CCDD", None, False)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientFilamentsByTag:
    @pytest.mark.parametrize("uid", ["", "S0395MB251230046650C3", "ABC"])
    def test_a_uid_spoolman_does_not_take_is_on_no_filament(self, uid):
        client, moonraker = rfid_spoolman_client()
        assert client.filaments_by_tag(uid) == []
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_keeps_only_filaments_that_hold_the_tag(self):
        holder = {"id": 7, "tags": [{"uid": "CCDD"}]}
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/filament?tag=CCDD"): [holder, {"id": 8, "tags": []}]})
        assert client.filaments_by_tag("ccdd") == [holder]
        assert moonraker.calls == [("GET", "/v1/filament?tag=CCDD", None, False)]
        assert moonraker.logger.messages == []

    def test_a_failed_lookup_is_an_error(self):
        client, moonraker = rfid_spoolman_client()
        with pytest.raises(SpoolmanLookupError) as raised:
            client.filaments_by_tag("CCDD")
        assert str(raised.value) == "Spoolman did not send its filament list"
        assert moonraker.logger.messages == []


class TestSpoolmanClientLinkSpoolTag:
    def test_links_with_a_format(self):
        client, moonraker = rfid_spoolman_client(
            {("POST", "/v1/spool/5/tag"): {"uid": "CCDD", "format": "ntag"}})
        assert client.link_spool_tag("5", "cc:dd", "ntag") == {"uid": "CCDD", "format": "ntag"}
        assert moonraker.calls == [
            ("POST", "/v1/spool/5/tag", {"uid": "CCDD", "format": "ntag"}, True)]
        assert moonraker.logger.messages == []

    def test_links_without_a_format(self):
        client, moonraker = rfid_spoolman_client(
            {("POST", "/v1/spool/5/tag"): {"uid": "CCDD"}})
        assert client.link_spool_tag(5, "CCDD") == {"uid": "CCDD"}
        assert moonraker.calls == [("POST", "/v1/spool/5/tag", {"uid": "CCDD"}, True)]
        assert moonraker.logger.messages == []

    def test_a_failed_link_is_none_and_logged(self):
        client, moonraker = rfid_spoolman_client()
        assert client.link_spool_tag(5, "CCDD") is None
        assert moonraker.logger.messages == [
            ("error", 'Spoolman POST /v1/spool/5/tag failed; request body: {"uid": "CCDD"}')]


class TestSpoolmanClientEnsureTagLinked:
    _FREE = {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [],
             ("GET", "/v1/filament?tag=CCDD"): []}

    @staticmethod
    def _client(routes: Dict[Tuple[str, str], Any], native: Optional[bool] = True
                ) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        """
        :param routes: the moonraker's Spoolman answers
        :param native: the client's native_tags
        :return tuple: (client, moonraker)
        """
        client, moonraker = rfid_spoolman_client(routes)
        client.native_tags = native
        return client, moonraker

    def test_links_a_free_tag(self):
        client, moonraker = self._client(
            {**self._FREE, ("POST", "/v1/spool/5/tag"): {"uid": "CCDD"}})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "cc:dd", "ntag") is True
        assert moonraker.calls == [
            ("GET", "/v1/spool?tag=CCDD&allow_archived=true", None, False),
            ("GET", "/v1/filament?tag=CCDD", None, False),
            ("POST", "/v1/spool/5/tag", {"uid": "CCDD", "format": "ntag"}, True)]
        assert moonraker.logger.messages == []

    def test_a_failed_link_is_false(self):
        client, moonraker = self._client(dict(self._FREE))
        assert client.ensure_tag_linked(5, None, "CCDD") is False
        assert moonraker.sent("POST", "/v1/spool/5/tag") == [{"uid": "CCDD"}]
        assert moonraker.logger.messages == [
            ("error", 'Spoolman POST /v1/spool/5/tag failed; request body: {"uid": "CCDD"}')]

    @pytest.mark.parametrize("answered", [
        {}, {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): []}])
    def test_the_link_is_tried_when_its_holder_cannot_be_looked_up(self, answered):
        client, moonraker = self._client(
            {**answered, ("POST", "/v1/spool/5/tag"): {"uid": "CCDD"}})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "CCDD") is True
        assert moonraker.sent("POST", "/v1/spool/5/tag") == [{"uid": "CCDD"}]
        assert moonraker.logger.messages == []

    def test_a_blank_uid_does_nothing(self):
        client, moonraker = self._client(dict(self._FREE))
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "") is False
        assert moonraker.calls == []

    def test_a_non_hex_uid_does_nothing(self):
        # A reader's serial in card_uids, which Spoolman answers with a 400.
        client, moonraker = self._client(dict(self._FREE))
        assert client.ensure_tag_linked(112, {"id": 112, "tags": []},
                                        "S0395MB251230046650C3") is False
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_an_older_server_does_nothing(self):
        client, moonraker = self._client(dict(self._FREE), native=False)
        assert client.ensure_tag_linked(5, {"id": 5}, "CCDD") is False
        assert moonraker.calls == []

    def test_an_unknown_server_is_asked_its_version_once(self):
        client, moonraker = self._client(
            {**self._FREE, ("GET", "/v1/info"): {"version": "0.26.1"}}, native=None)
        assert client.ensure_tag_linked(5, {"id": 5}, "CCDD") is False
        assert client.ensure_tag_linked(5, {"id": 5}, "CCDD") is False
        assert moonraker.calls == [("GET", "/v1/info", None, False)]
        assert client.native_tags is False

    def test_an_unknown_server_reporting_0_27_links(self):
        client, moonraker = self._client(
            {**self._FREE, ("GET", "/v1/info"): {"version": "0.27.1"},
             ("POST", "/v1/spool/5/tag"): {"uid": "CCDD"}}, native=None)
        assert client.ensure_tag_linked(5, {"id": 5}, "CCDD") is True
        assert client.native_tags is True
        assert moonraker.sent("POST", "/v1/spool/5/tag") == [{"uid": "CCDD"}]

    def test_an_odd_length_uid_does_nothing(self):
        # Spoolman rejects a UID that is not whole bytes.
        client, moonraker = self._client(dict(self._FREE))
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "ABC") is False
        assert moonraker.calls == []

    def test_a_tag_the_spool_already_carries_does_nothing(self):
        client, moonraker = self._client(dict(self._FREE))
        assert client.ensure_tag_linked(5, {"id": 5, "tags": [{"uid": "CCDD"}]},
                                        "cc-dd") is False
        assert moonraker.calls == []

    def test_a_tag_on_another_spool_is_reported_not_moved(self):
        client, moonraker = self._client(
            {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [{"id": 9,
                                                                  "tags": [{"uid": "CCDD"}]}]})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "CCDD") is False
        assert moonraker.sent("POST", "/v1/spool/5/tag") == []
        assert moonraker.logger.messages == [
            ("warning", "Spoolman: tag CCDD is already linked to spool #9, so it was not "
                        "linked to spool #5. If this spool is the right one, use Move it "
                        "here in Spoolman.")]

    def test_a_tag_on_a_filament_stays_there_quietly(self):
        # A tag linked to a filament names the filament, not one spool.
        client, moonraker = self._client(
            {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [],
             ("GET", "/v1/filament?tag=CCDD"): [{"id": 7, "tags": [{"uid": "CCDD"}]}]})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "CCDD") is False
        assert moonraker.sent("POST", "/v1/spool/5/tag") == []
        assert moonraker.logger.messages == [
            ("debug", "Spoolman: tag CCDD identifies filament #7, so it is not linked to "
                      "spool #5")]

    def test_a_tag_on_an_archived_spool_is_moved_here(self):
        archived = {"id": 9, "archived": True, "tags": [{"uid": "CCDD"}]}
        client, moonraker = self._client(
            {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [archived],
             ("DELETE", "/v1/spool/9/tag/CCDD"): None,
             ("GET", "/v1/spool/9"): {"id": 9, "archived": True, "tags": []},
             ("POST", "/v1/spool/5/tag"): {"uid": "CCDD"}})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "CCDD", "bambu") is True
        assert moonraker.calls == [
            ("GET", "/v1/spool?tag=CCDD&allow_archived=true", None, False),
            ("DELETE", "/v1/spool/9/tag/CCDD", None, False),
            ("GET", "/v1/spool/9", None, False),
            ("POST", "/v1/spool/5/tag", {"uid": "CCDD", "format": "bambu"}, True)]
        assert moonraker.logger.messages == [
            ("info", "Spoolman: moved tag CCDD from archived spool #9 to spool #5")]

    def test_a_tag_an_archived_spool_will_not_let_go_is_not_linked(self):
        archived = {"id": 9, "archived": True, "tags": [{"uid": "CCDD"}]}
        client, moonraker = self._client(
            {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [archived],
             ("GET", "/v1/spool/9"): archived})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "CCDD") is False
        assert moonraker.sent("POST", "/v1/spool/5/tag") == []
        assert moonraker.logger.messages == [
            ("error", "Spoolman DELETE /v1/spool/9/tag/CCDD failed; spool #9 still holds tag "
                      "CCDD")]

    def test_a_stale_record_of_this_spool_says_nothing(self):
        # The record was read before the link landed: Spoolman already has it here.
        client, moonraker = self._client(
            {("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [{"id": 5,
                                                                  "tags": [{"uid": "CCDD"}]}]})
        assert client.ensure_tag_linked(5, {"id": 5, "tags": []}, "CCDD") is False
        assert moonraker.sent("POST", "/v1/spool/5/tag") == []
        assert moonraker.logger.messages == []


class TestSpoolmanClientReportScan:
    _SCAN = ("POST", "/v1/tag/scan")

    @staticmethod
    def _client(native: Optional[bool] = True, answer: Any = None
                ) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        """
        :param native: the client's native_tags
        :param answer: what Spoolman answers the scan with
        :return tuple: (client, moonraker)
        """
        client, moonraker = rfid_spoolman_client({("POST", "/v1/tag/scan"): answer})
        client.native_tags = native
        return client, moonraker

    def test_reports_with_name_and_format(self):
        client, moonraker = self._client(answer={"matched_spool_id": 5})
        assert client.report_scan("afc-lava-lane4", "cc:dd", "lava lane4", "ntag",
                                  now=10.0) == {"matched_spool_id": 5}
        assert moonraker.calls == [
            ("POST", "/v1/tag/scan", {"uid": "CCDD", "reader_id": "afc-lava-lane4",
                                      "name": "lava lane4", "format": "ntag"}, False)]
        assert client._last_scans == {"afc-lava-lane4": ("CCDD", 10.0)}
        assert moonraker.logger.messages == []

    def test_reports_without_name_or_format(self):
        client, moonraker = self._client()
        assert client.report_scan("r1", "CCDD", now=1.0) is None
        assert moonraker.sent(*self._SCAN) == [{"uid": "CCDD", "reader_id": "r1"}]
        # A failed report is not logged.
        assert moonraker.logger.messages == []

    def test_uses_the_monotonic_clock_by_default(self, monkeypatch):
        client, moonraker = self._client()
        monkeypatch.setattr(time, "monotonic", lambda: 77.0)
        client.report_scan("r1", "CCDD")
        assert client._last_scans == {"r1": ("CCDD", 77.0)}

    def test_a_repeat_within_the_window_is_not_reported(self):
        client, moonraker = self._client()
        client.report_scan("r1", "CCDD", now=100.0)
        client.report_scan("r1", "ccdd", now=100.0 + 29.9)
        assert len(moonraker.sent(*self._SCAN)) == 1
        assert client._last_scans == {"r1": ("CCDD", 100.0)}

    def test_a_repeat_after_the_window_is_reported(self):
        client, moonraker = self._client()
        client.report_scan("r1", "CCDD", now=100.0)
        client.report_scan("r1", "CCDD", now=130.0)
        assert len(moonraker.sent(*self._SCAN)) == 2
        assert client._last_scans == {"r1": ("CCDD", 130.0)}

    def test_another_tag_on_the_reader_is_reported(self):
        client, moonraker = self._client()
        client.report_scan("r1", "CCDD", now=100.0)
        client.report_scan("r1", "EEFF", now=101.0)
        assert [b["uid"] for b in moonraker.sent(*self._SCAN)] == ["CCDD", "EEFF"]

    def test_the_same_tag_on_another_reader_is_reported(self):
        client, moonraker = self._client()
        client.report_scan("r1", "CCDD", now=100.0)
        client.report_scan("r2", "CCDD", now=101.0)
        assert [b["reader_id"] for b in moonraker.sent(*self._SCAN)] == ["r1", "r2"]

    def test_a_blank_uid_is_not_reported(self):
        client, moonraker = self._client()
        assert client.report_scan("r1", "", now=1.0) is None
        assert moonraker.calls == [] and client._last_scans == {}

    def test_an_older_server_is_not_told(self):
        client, moonraker = self._client(native=False)
        assert client.report_scan("r1", "CCDD", now=1.0) is None
        assert moonraker.calls == [] and client._last_scans == {}

    def test_an_unknown_server_is_not_told(self):
        # Its version is asked; one that does not answer is not told of the scan.
        client, moonraker = self._client(native=None)
        assert client.report_scan("r1", "CCDD", now=1.0) is None
        assert moonraker.calls == [("GET", "/v1/info", None, False)]

    def test_a_non_hex_uid_is_not_reported(self):
        client, moonraker = self._client()
        assert client.report_scan("r1", "S0395MB25", now=1.0) is None
        assert moonraker.calls == [] and client._last_scans == {}


class TestSpoolmanClientLog:
    def test_the_moonraker_logger_by_default(self):
        client, moonraker = rfid_spoolman_client()
        assert client._log() is moonraker.logger

    def test_the_thread_logger_inside_logging_to(self):
        client, moonraker = rfid_spoolman_client()
        other = AceLogger()
        with client.logging_to(other):
            assert client._log() is other
        assert client._log() is moonraker.logger


class TestSpoolmanClientGetOrCreateVendor:
    def test_exact_case_insensitive_match(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/vendor?name=Bambu%20Lab"): [
                {"id": 1, "name": "Other"}, {"id": 2, "name": " bambu lab "}]})
        assert client.get_or_create_vendor("Bambu Lab") == {"id": 2, "name": " bambu lab "}
        assert moonraker.calls == [("GET", "/v1/vendor?name=Bambu%20Lab", None, False)]
        assert moonraker.logger.messages == []

    def test_no_exact_match_returns_first(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/vendor?name=Elegoo"): [
                {"id": 3, "name": "Bambu X"}, {"id": 4, "name": "Bambu Y"}]})
        assert client.get_or_create_vendor("Elegoo") == {"id": 3, "name": "Bambu X"}
        assert moonraker.calls == [("GET", "/v1/vendor?name=Elegoo", None, False)]
        assert moonraker.logger.messages == []

    def test_empty_list_creates_vendor(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/vendor?name=New"): [],
            ("POST", "/v1/vendor"): {"id": 9, "name": "New"}})
        assert client.get_or_create_vendor("New") == {"id": 9, "name": "New"}
        assert moonraker.calls == [("GET", "/v1/vendor?name=New", None, False),
                                   ("POST", "/v1/vendor", {"name": "New"}, True)]
        assert moonraker.logger.messages == []

    def test_a_failed_lookup_creates_no_vendor(self):
        client, moonraker = rfid_spoolman_client({("POST", "/v1/vendor"): {"id": 10}})
        with pytest.raises(SpoolmanLookupError) as raised:
            client.get_or_create_vendor("X")
        assert str(raised.value) == "Spoolman did not send its vendor list"
        assert moonraker.calls == [("GET", "/v1/vendor?name=X", None, False)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientCreateFilament:
    @staticmethod
    def _client() -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        """
        :return tuple: a client whose filament POST answers {"id": 1}
        """
        return rfid_spoolman_client({("POST", "/v1/filament"): {"id": 1}})

    def test_minimal_only_name(self):
        client, moonraker = self._client()
        assert client.create_filament(name="X") == {"id": 1}
        assert moonraker.calls == [("POST", "/v1/filament", {"name": "X"}, True)]
        assert moonraker.logger.messages == []

    def test_all_scalar_fields(self):
        client, moonraker = self._client()
        client.create_filament(
            name="X", vendor_id=2, material="PLA", density=1.24, diameter=1.75,
            color_hex="#00ff00", settings_extruder_temp=220, settings_bed_temp=60,
            weight=1000, spool_weight=250, article_number="SKU")
        assert moonraker.sent("POST", "/v1/filament") == [{
            "name": "X", "vendor_id": 2, "material": "PLA", "density": 1.24,
            "diameter": 1.75, "color_hex": "00ff00", "settings_extruder_temp": 220,
            "settings_bed_temp": 60, "weight": 1000, "spool_weight": 250,
            "article_number": "SKU"}]
        assert moonraker.logger.messages == []

    def test_multi_color_list_drops_color_hex_default_direction(self):
        client, moonraker = self._client()
        client.create_filament(name="X", color_hex="#aaaaaa",
                               multi_color_hexes=["#aa0000", "00bb00"])
        assert moonraker.sent("POST", "/v1/filament") == [{
            "name": "X", "multi_color_hexes": "aa0000,00bb00",
            "multi_color_direction": "coaxial"}]
        assert moonraker.logger.messages == []

    def test_multi_color_explicit_direction(self):
        client, moonraker = self._client()
        client.create_filament(name="X", multi_color_hexes=["aa0000", "00bb00"],
                               multi_color_direction="longitudinal")
        assert moonraker.sent("POST", "/v1/filament") == [{
            "name": "X", "multi_color_hexes": "aa0000,00bb00",
            "multi_color_direction": "longitudinal"}]
        assert moonraker.logger.messages == []


class TestSpoolmanClientUpdateFilament:
    def test_empty_fields_noop(self):
        client, moonraker = rfid_spoolman_client()
        assert client.update_filament(5, {}) is None
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_patches_fields(self):
        client, moonraker = rfid_spoolman_client({("PATCH", "/v1/filament/5"): {"id": 5}})
        assert client.update_filament(5, {"material": "PLA"}) == {"id": 5}
        assert moonraker.calls == [("PATCH", "/v1/filament/5", {"material": "PLA"}, True)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientCreateSpool:
    def test_minimal(self):
        client, moonraker = rfid_spoolman_client({("POST", "/v1/spool"): {"id": 1}})
        assert client.create_spool(filament_id=7) == {"id": 1}
        assert moonraker.calls == [("POST", "/v1/spool", {"filament_id": 7}, True)]
        assert moonraker.logger.messages == []

    def test_all_weights(self):
        client, moonraker = rfid_spoolman_client({("POST", "/v1/spool"): {"id": 1}})
        client.create_spool(filament_id=7, initial_weight=1000,
                            remaining_weight=900, spool_weight=250)
        assert moonraker.sent("POST", "/v1/spool") == [{
            "filament_id": 7, "initial_weight": 1000, "remaining_weight": 900,
            "spool_weight": 250}]
        assert moonraker.logger.messages == []


class TestSpoolmanClientEnsureFields:
    @pytest.mark.parametrize("kind, key, name, field_type", [
        ("spool", "card_uids", "Card UIDs", "text"),
        ("spool", "flow_k", "Flow K", "float"),
        ("spool", "tray_uid", "Tray UID", "text"),
        ("filament", "variant", "Variant", "text"),
        ("filament", "drying_temp_c", "Drying temp (C)", "integer"),
        ("filament", "drying_time_h", "Drying time (h)", "integer")])
    def test_a_missing_field_is_created_once(self, kind, key, name, field_type):
        client, moonraker = rfid_spoolman_client({
            ("GET", f"/v1/field/{kind}"): ["junk", {"key": "other"}],
            ("POST", f"/v1/field/{kind}/{key}"): [{"key": key}]})
        client._ensure_fields(kind, key)
        client._ensure_fields(kind, key)
        assert moonraker.calls == [
            ("GET", f"/v1/field/{kind}", None, False),
            ("POST", f"/v1/field/{kind}/{key}", {"name": name, "field_type": field_type}, True)]
        assert client._known_fields == {(kind, key)}
        assert moonraker.logger.messages == []

    def test_a_field_spoolman_has_is_left_as_it_is(self):
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/field/spool"): ["junk", {"key": "flow_k"}]})
        client._ensure_fields("spool", "flow_k")
        client._ensure_fields("spool", "flow_k")
        assert moonraker.calls == [("GET", "/v1/field/spool", None, False)]
        assert client._known_fields == {("spool", "flow_k")}

    def test_only_the_missing_one_of_two_is_created(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/field/filament"): [{"key": "drying_time_h"}],
            ("POST", "/v1/field/filament/drying_temp_c"): [{"key": "drying_temp_c"}]})
        client._ensure_fields("filament", "drying_temp_c", "drying_time_h")
        assert [call[:2] for call in moonraker.calls] == [
            ("GET", "/v1/field/filament"), ("POST", "/v1/field/filament/drying_temp_c")]
        assert client._known_fields == {("filament", "drying_temp_c"),
                                        ("filament", "drying_time_h")}

    @pytest.mark.parametrize("answer", [None, {"detail": "x"}])
    def test_an_unanswered_list_creates_nothing_and_is_asked_again(self, answer):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/field/spool"): answer,
            ("POST", "/v1/field/spool/tray_uid"): [{"key": "tray_uid"}]})
        client._ensure_fields("spool", "tray_uid")
        assert client._known_fields == set()
        moonraker.routes[("GET", "/v1/field/spool")] = []
        client._ensure_fields("spool", "tray_uid")
        assert [call[:2] for call in moonraker.calls] == [
            ("GET", "/v1/field/spool"), ("GET", "/v1/field/spool"),
            ("POST", "/v1/field/spool/tray_uid")]
        assert client._known_fields == {("spool", "tray_uid")}

    def test_a_refused_field_is_tried_again(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/field/spool"): []})
        client._ensure_fields("spool", "tray_uid")
        assert client._known_fields == set()
        moonraker.routes[("POST", "/v1/field/spool/tray_uid")] = [{"key": "tray_uid"}]
        client._ensure_fields("spool", "tray_uid")
        assert len(moonraker.sent("POST", "/v1/field/spool/tray_uid")) == 2
        assert client._known_fields == {("spool", "tray_uid")}

    def test_spool_and_filament_fields_are_told_apart(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/field/filament"): []})
        client._known_fields.add(("spool", "variant"))
        client._ensure_fields("filament", "variant")
        assert len(moonraker.sent("POST", "/v1/field/filament/variant")) == 1


class TestSpoolmanClientWriteTrayUid:
    def test_writes_the_field_and_keeps_the_others(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/field/spool"): [{"key": "tray_uid"}],
            ("GET", "/v1/spool/7"): {"id": 7, "extra": {"card_uids": '"AABBCCDD"'}},
            ("PATCH", "/v1/spool/7"): {"id": 7}})
        assert client.write_tray_uid(7, "CF34CF1D212F46B5BC8561E05EB644C8") == {"id": 7}
        # Lower-cased for storage, and card_uids is untouched beside it.
        assert moonraker.calls == [
            ("GET", "/v1/field/spool", None, False),
            ("GET", "/v1/spool/7", None, True),
            ("PATCH", "/v1/spool/7",
             {"extra": {"card_uids": '"AABBCCDD"',
                        "tray_uid": '"cf34cf1d212f46b5bc8561e05eb644c8"'}}, True)]
        assert client._known_fields == {("spool", "tray_uid")}
        assert moonraker.logger.messages == []

    def test_nothing_to_write_is_a_no_op(self):
        client, moonraker = rfid_spoolman_client()
        assert client.write_tray_uid(7, "") is None
        assert client.write_tray_uid(7, "0" * 32) is None   # an unread field
        assert moonraker.calls == []
        assert moonraker.logger.messages == []


class TestSpoolmanClientWriteFilamentDrying:
    _GET = ("GET", "/v1/field/filament", None, False)
    _POST_TEMP = ("POST", "/v1/field/filament/drying_temp_c",
                  {"name": "Drying temp (C)", "field_type": "integer"}, True)
    _POST_TIME = ("POST", "/v1/field/filament/drying_time_h",
                  {"name": "Drying time (h)", "field_type": "integer"}, True)

    @staticmethod
    def _client(fields: Optional[List[Dict[str, str]]] = None
                ) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        """
        :param fields: the filament extra fields Spoolman already has
        :return tuple: a client whose writes all succeed
        """
        return rfid_spoolman_client({
            ("GET", "/v1/field/filament"): list(fields or []),
            ("POST", "/v1/field/filament/drying_temp_c"): {"ok": True},
            ("POST", "/v1/field/filament/drying_time_h"): {"ok": True},
            ("PATCH", "/v1/filament/1"): {"ok": True},
            ("PATCH", "/v1/filament/2"): {"ok": True},
            ("PATCH", "/v1/filament/7"): {"ok": True}})

    def test_noop_when_both_unset(self):
        client, moonraker = self._client()
        assert client.write_filament_drying(1, None, None) is None
        assert moonraker.calls == []                  # not even the ensure GET
        assert moonraker.logger.messages == []

    def test_writes_both_fields(self):
        client, moonraker = self._client()
        assert client.write_filament_drying(7, 70, 8) == {"ok": True}
        assert moonraker.calls == [
            self._GET, self._POST_TEMP, self._POST_TIME,
            ("PATCH", "/v1/filament/7",
             {"extra": {"drying_temp_c": "70", "drying_time_h": "8"}}, True)]
        assert moonraker.logger.messages == []

    def test_temp_only(self):
        client, moonraker = self._client()
        client.write_filament_drying(7, 65, None)
        assert moonraker.sent("PATCH", "/v1/filament/7") == [
            {"extra": {"drying_temp_c": "65"}}]
        assert moonraker.logger.messages == []

    def test_time_only(self):
        client, moonraker = self._client()
        assert client.write_filament_drying(2, None, 6) == {"ok": True}
        assert moonraker.sent("PATCH", "/v1/filament/2") == [
            {"extra": {"drying_time_h": "6"}}]
        assert moonraker.logger.messages == []

    def test_noop_when_values_current(self):
        client, moonraker = self._client()
        current = {"drying_temp_c": "70", "drying_time_h": "8"}
        assert client.write_filament_drying(7, 70, 8, current_extra=current) is None
        assert moonraker.calls == [self._GET, self._POST_TEMP, self._POST_TIME]
        assert moonraker.logger.messages == []

    def test_ensure_creates_fields_once(self):
        client, moonraker = self._client()
        client.write_filament_drying(1, 70, 8)
        client.write_filament_drying(2, 60, 6)
        assert moonraker.calls == [
            self._GET, self._POST_TEMP, self._POST_TIME,
            ("PATCH", "/v1/filament/1",
             {"extra": {"drying_temp_c": "70", "drying_time_h": "8"}}, True),
            ("PATCH", "/v1/filament/2",
             {"extra": {"drying_temp_c": "60", "drying_time_h": "6"}}, True)]
        assert moonraker.logger.messages == []

    def test_ensure_skips_existing_fields(self):
        client, moonraker = self._client(
            [{"key": "drying_temp_c"}, {"key": "drying_time_h"}])
        client.write_filament_drying(1, 70, 8)
        assert moonraker.calls == [
            self._GET,
            ("PATCH", "/v1/filament/1",
             {"extra": {"drying_temp_c": "70", "drying_time_h": "8"}}, True)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientWriteFilamentVariant:
    _ROUTES = {("GET", "/v1/field/filament"): [],
               ("POST", "/v1/field/filament/variant"): {"ok": 1},
               ("PATCH", "/v1/filament/5"): {"ok": 1}}
    _ENSURE = [("GET", "/v1/field/filament", None, False),
               ("POST", "/v1/field/filament/variant",
                {"name": "Variant", "field_type": "text"}, True)]

    def test_noop_when_empty(self):
        client, moonraker = rfid_spoolman_client(dict(self._ROUTES))
        assert client.write_filament_variant(5, "") is None
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_noop_when_already_current(self):
        client, moonraker = rfid_spoolman_client(dict(self._ROUTES))
        current = {"variant": '"Matte"'}
        assert client.write_filament_variant(5, "Matte", current_extra=current) is None
        assert moonraker.calls == self._ENSURE
        assert moonraker.logger.messages == []

    def test_writes_variant_merged(self):
        client, moonraker = rfid_spoolman_client(dict(self._ROUTES))
        result = client.write_filament_variant(5, "Silk", current_extra={"other": "x"})
        assert result == {"ok": 1}
        assert moonraker.calls == self._ENSURE + [
            ("PATCH", "/v1/filament/5", {"extra": {"other": "x", "variant": '"Silk"'}},
             True)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientPatchSpool:
    def test_noop_when_nothing(self):
        client, moonraker = rfid_spoolman_client()
        assert client._patch_spool(5) is None
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_lot_nr_only(self):
        client, moonraker = rfid_spoolman_client({("PATCH", "/v1/spool/5"): {"ok": 1}})
        assert client._patch_spool(5, lot_nr="2024-01") == {"ok": 1}
        assert moonraker.calls == [("PATCH", "/v1/spool/5", {"lot_nr": "2024-01"}, True)]
        assert moonraker.logger.messages == []

    def test_extra_updates_merges_existing(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/5"): {"id": 5, "extra": {"keep": "1"}},
            ("PATCH", "/v1/spool/5"): {"ok": 1}})
        assert client._patch_spool(5, extra_updates={"new": "2"}) == {"ok": 1}
        assert moonraker.calls == [
            ("GET", "/v1/spool/5", None, True),
            ("PATCH", "/v1/spool/5", {"extra": {"keep": "1", "new": "2"}}, True)]
        assert moonraker.logger.messages == []

    def test_a_spool_that_cannot_be_read_is_not_written(self):
        client, moonraker = rfid_spoolman_client({("PATCH", "/v1/spool/9"): {"ok": 1}})
        assert client._patch_spool(9, lot_nr="2024-01", extra_updates={"new": "2"}) is None
        assert moonraker.calls == [("GET", "/v1/spool/9", None, True)]

    def test_a_spool_without_extra_fields_gets_its_first(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/9"): {}, ("PATCH", "/v1/spool/9"): {"ok": 1}})
        assert client._patch_spool(9, extra_updates={"new": "2"}) == {"ok": 1}
        assert moonraker.sent("PATCH", "/v1/spool/9") == [{"extra": {"new": "2"}}]
        assert moonraker.logger.messages == []


class TestSpoolmanClientWriteSpoolMetadata:
    def test_noop_when_nothing(self):
        client, moonraker = rfid_spoolman_client()
        assert client.write_spool_metadata(5, lot_nr=None, uid=None) is None
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_lot_nr_only_no_uid(self):
        client, moonraker = rfid_spoolman_client({("PATCH", "/v1/spool/5"): {"ok": 1}})
        assert client.write_spool_metadata(5, lot_nr="2024-05", uid="") == {"ok": 1}
        assert moonraker.calls == [("PATCH", "/v1/spool/5", {"lot_nr": "2024-05"}, True)]
        assert moonraker.logger.messages == []

    def test_an_older_server_keeps_the_uid_in_card_uids(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/field/spool"): [],
            ("POST", "/v1/field/spool/card_uids"): {"ok": 1},
            ("GET", "/v1/spool/5"): {"id": 5, "extra": {"card_uids": '"AABB"'}},
            ("PATCH", "/v1/spool/5"): {"ok": 1}})
        assert client.write_spool_metadata(5, lot_nr="2024-05", uid="cc:dd") == {"ok": 1}
        assert moonraker.calls == [
            ("GET", "/v1/spool/5", None, True),
            ("GET", "/v1/field/spool", None, False),
            ("POST", "/v1/field/spool/card_uids",
             {"name": "Card UIDs", "field_type": "text"}, True),
            ("GET", "/v1/spool/5", None, True),
            ("PATCH", "/v1/spool/5",
             {"lot_nr": "2024-05", "extra": {"card_uids": '"AABB,CCDD"'}}, True)]
        assert client._known_fields == {("spool", "card_uids")}
        assert client.native_tags is False
        assert moonraker.logger.messages == []

    def test_an_older_server_that_does_not_send_the_spool_keeps_its_card_uids(self):
        client, moonraker = rfid_spoolman_client({("PATCH", "/v1/spool/5"): {"ok": 1}})
        client.native_tags = False
        assert client.write_spool_metadata(5, uid="cc:dd") is None
        assert client.write_spool_metadata(5, lot_nr="2024-05", uid="cc:dd") == {"ok": 1}
        assert moonraker.calls == [
            ("GET", "/v1/spool/5", None, True), ("GET", "/v1/spool/5", None, True),
            ("PATCH", "/v1/spool/5", {"lot_nr": "2024-05"}, True)]

    def test_a_native_server_that_does_not_send_the_spool_still_links_the_tag(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [],
            ("GET", "/v1/filament?tag=CCDD"): [],
            ("POST", "/v1/spool/5/tag"): {"uid": "CCDD"}})
        client.native_tags = True
        assert client.write_spool_metadata(5, uid="cc:dd") is None
        assert moonraker.sent("POST", "/v1/spool/5/tag") == [{"uid": "CCDD"}]

    def test_a_native_server_links_the_tag_and_empties_card_uids(self):
        spool = {"id": 5, "extra": {"card_uids": '"AABB"'}, "tags": [{"uid": "AABB"}]}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/5"): spool,
            ("GET", "/v1/spool?tag=CCDD&allow_archived=true"): [],
            ("GET", "/v1/filament?tag=CCDD"): [],
            ("POST", "/v1/spool/5/tag"): {"uid": "CCDD"},
            ("PATCH", "/v1/spool/5"): {"ok": 1}})
        assert client.write_spool_metadata(5, uid="cc:dd", tag_format="ntag") == {"ok": 1}
        assert moonraker.calls == [
            ("GET", "/v1/spool/5", None, True),
            ("GET", "/v1/spool?tag=CCDD&allow_archived=true", None, False),
            ("GET", "/v1/filament?tag=CCDD", None, False),
            ("POST", "/v1/spool/5/tag", {"uid": "CCDD", "format": "ntag"}, True),
            ("GET", "/v1/spool/5", None, True),
            ("PATCH", "/v1/spool/5", {"extra": {"card_uids": '""'}}, True)]
        assert client.native_tags is True
        assert client._known_fields == set()
        assert moonraker.logger.messages == []

    def test_a_native_server_moves_old_card_uids_to_native_links(self):
        spool = {"id": 5, "extra": {"card_uids": '"AABB,S0395"'}, "tags": [{"uid": "CCDD"}]}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/5"): spool,
            ("GET", "/v1/spool?tag=AABB&allow_archived=true"): [],
            ("GET", "/v1/filament?tag=AABB"): [],
            ("POST", "/v1/spool/5/tag"): {"uid": "AABB"},
            ("PATCH", "/v1/spool/5"): {"ok": 1}})
        assert client.write_spool_metadata(5, uid="CCDD") == {"ok": 1}
        # CCDD is already linked; AABB is moved over; S0395 is not a UID Spoolman takes.
        assert moonraker.sent("POST", "/v1/spool/5/tag") == [{"uid": "AABB"}]
        assert moonraker.sent("PATCH", "/v1/spool/5") == [{"extra": {"card_uids": '""'}}]
        assert moonraker.logger.messages == []

    def test_a_native_server_with_no_card_uids_writes_nothing_more(self):
        spool = {"id": 5, "extra": {}, "tags": [{"uid": "CCDD"}]}
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool/5"): spool})
        assert client.write_spool_metadata(5, uid="CCDD") is None
        assert moonraker.calls == [("GET", "/v1/spool/5", None, True)]
        assert moonraker.logger.messages == []


class TestSpoolmanClientGetSpool:
    def test_reads_through_the_spoolman_proxy(self):
        # Not through AFC_moonraker.get_spool: that one is a queued callback API
        # now and returns None to a synchronous caller.
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool/3"): {"id": 3}})
        assert client.get_spool("3") == {"id": 3}
        assert moonraker.calls == [("GET", "/v1/spool/3", None, True)]
        assert moonraker.fetches == []
        assert client.native_tags is False
        assert moonraker.logger.messages == []

    def test_a_spool_with_tags_means_native_tags(self):
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool/3"): {"id": 3, "tags": []}})
        assert client.get_spool(3) == {"id": 3, "tags": []}
        assert client.native_tags is True
        assert moonraker.logger.messages == []

    def test_a_non_dict_answer_is_no_spool(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool/3"): "not a spool"})
        assert client.get_spool(3) is None
        assert client.native_tags is None
        assert moonraker.logger.messages == []


class TestSpoolmanClientReadFlowK:
    @staticmethod
    def _client(spool: Any) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        """
        :param spool: what Spoolman answers for spool 1
        :return tuple: (client, moonraker)
        """
        return rfid_spoolman_client({("GET", "/v1/spool/1"): spool})

    def test_a_spool_not_sent_is_an_error(self):
        client, moonraker = self._client(None)
        with pytest.raises(SpoolmanLookupError, match="^Spoolman did not send spool 1$"):
            client.read_flow_k(1)
        assert moonraker.calls == [("GET", "/v1/spool/1", None, True)]
        assert moonraker.logger.messages == []

    def test_reads_value(self):
        client, moonraker = self._client({"id": 1, "extra": {"flow_k": "1.234567"}})
        assert client.read_flow_k(1) == 1.234567
        assert moonraker.logger.messages == []

    def test_none_when_field_absent(self):
        client, moonraker = self._client({"id": 1, "extra": {}})
        assert client.read_flow_k(1) is None
        assert moonraker.logger.messages == []

    def test_none_when_empty_string(self):
        client, moonraker = self._client({"id": 1, "extra": {"flow_k": ""}})
        assert client.read_flow_k(1) is None
        assert moonraker.logger.messages == []

    def test_none_on_invalid_value(self):
        client, moonraker = self._client({"id": 1, "extra": {"flow_k": "not-json{"}})
        assert client.read_flow_k(1) is None
        assert moonraker.logger.messages == []


class TestSpoolmanClientWriteFlowK:
    def test_none_when_no_spool(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/field/spool"): [],
            ("POST", "/v1/field/spool/flow_k"): {"ok": 1}})
        assert client.write_flow_k(1, 1.5) is None
        assert moonraker.calls == [
            ("GET", "/v1/field/spool", None, False),
            ("POST", "/v1/field/spool/flow_k", {"name": "Flow K", "field_type": "float"},
             True),
            ("GET", "/v1/spool/1", None, True)]
        assert moonraker.logger.messages == []

    def test_writes_rounded_k_merged(self):
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/field/spool"): [{"key": "flow_k"}],
            ("GET", "/v1/spool/1"): {"id": 1, "extra": {"keep": "x"}},
            ("PATCH", "/v1/spool/1"): {"ok": 1}})
        assert client.write_flow_k(1, 1.23456789) == {"ok": 1}
        assert moonraker.sent("PATCH", "/v1/spool/1") == [
            {"extra": {"keep": "x", "flow_k": "1.234568"}}]
        assert moonraker.logger.messages == []


class TestBedTempForMaterial:
    def test_an_unknown_material_claims_nothing_rather_than_guessing_pla(self):
        # Density has a defensible generic default; a bed temperature does not.
        assert bed_temp_for_material("PEEK") is None
        assert bed_temp_for_material("Snapmaker Mystery") is None
        assert bed_temp_for_material("") is None

    def test_separator_and_case_handling_matches_the_density_table(self):
        for spelling in ("PETG-CF", "petg cf", "petg_cf", "PETG/CF", "PetgCf"):
            assert bed_temp_for_material(spelling) == 70, spelling
        # Longest prefix, so a variant falls back to its base rather than missing.
        assert bed_temp_for_material("PLA Basic") == 55
        assert bed_temp_for_material("ABS Something") == 90
        assert bed_temp_for_material("PVA") == 45

    def test_pctg_and_ppa_do_not_take_another_materials_row(self):
        assert bed_temp_for_material("PCTG-GF") == 70
        assert bed_temp_for_material("PPA-CF") == 100
        assert bed_temp_for_material("PC-CF") == 100


class TestNormUid:
    def test_norm_uid_separator_and_case_insensitive(self):
        assert _norm_uid("E5:CA:F0:A1") == "E5CAF0A1"
        assert _norm_uid("e5-ca-f0-a1") == "E5CAF0A1"
        assert _norm_uid("e5 ca_f0 a1") == "E5CAF0A1"
        assert _norm_uid("") == ""
        assert _norm_uid(None) == ""

    def test_norm_uid_distinct_uids_differ(self):
        assert _norm_uid("56A36AEA") == "56A36AEA"
        assert _norm_uid("26a36aea") == "26A36AEA"


class TestDecodeExtra:
    def test_absent_returns_none(self):
        assert _decode_extra({}, "k") is None
        assert _decode_extra(None, "k") is None

    def test_empty_string_returns_none(self):
        assert _decode_extra({"k": ""}, "k") is None

    def test_valid_json_decoded(self):
        assert _decode_extra({"k": "[1, 2]"}, "k") == [1, 2]

    def test_non_json_returns_raw(self):
        assert _decode_extra({"k": "not json{"}, "k") == "not json{"


class TestSpoolUids:
    def test_no_card_uids_empty(self):
        assert _spool_uids({"extra": {}}) == set()
        assert _spool_uids({"extra": None}) == set()

    def test_blank_parts_skipped(self):
        spool = {"extra": {"card_uids": '"aa:bb,,  ,CCDD"'}}
        assert _spool_uids(spool) == {"AABB", "CCDD"}

    def test_native_tags_and_card_uids_both_count(self):
        spool = {"extra": {"card_uids": '"AABB"'}, "tags": [{"uid": "cc:dd"}]}
        assert _spool_uids(spool) == {"AABB", "CCDD"}


class TestCardUids:
    def test_reads_card_uids_only(self):
        spool = {"extra": {"card_uids": '"aa:bb,,CCDD"'}, "tags": [{"uid": "EEFF"}]}
        assert _card_uids(spool) == {"AABB", "CCDD"}

    def test_no_card_uids_empty(self):
        assert _card_uids({"extra": None}) == set()


class TestSpoolTagUids:
    def test_normalizes_and_skips_junk(self):
        record = {"tags": [{"uid": "cc:dd"}, "junk", {"uid": ""}, {}]}
        assert _spool_tag_uids(record) == {"CCDD"}

    def test_no_tags_empty(self):
        assert _spool_tag_uids({"id": 1}) == set()
        assert _spool_tag_uids({"tags": None}) == set()


class TestNormTrayUid:
    def test_normalizes_and_rejects(self):
        assert _norm_tray_uid("CF34CF1D") == "cf34cf1d"
        assert _norm_tray_uid(" cf34:cf1d-0000 ") == "cf34cf1d0000"
        # All-zero is an unread field, not a roll, and neither is junk.
        assert _norm_tray_uid("0" * 32) == ""
        assert _norm_tray_uid("nothex") == ""
        assert _norm_tray_uid(" : ") == ""
        assert _norm_tray_uid(None) == ""


class TestMatchSpoolForTag:
    @staticmethod
    def _roll(sid: int, uids: List[str], tray: Optional[str] = None) -> Dict[str, Any]:
        """
        :param sid: spool id
        :param uids: chip UIDs in card_uids
        :param tray: roll id in tray_uid, if any
        :return dict: a Spoolman spool record, extra fields JSON-encoded
        """
        extra = {"card_uids": json.dumps(",".join(uids))}
        if tray:
            extra["tray_uid"] = json.dumps(tray)
        return {"id": sid, "extra": extra}

    @staticmethod
    def _client(spools: Any) -> Tuple[SpoolmanClient, RfidSpoolmanMoonraker]:
        """
        :param spools: Spoolman's spool listing
        :return tuple: (client, moonraker)
        """
        return rfid_spoolman_client({("GET", "/v1/spool"): spools})

    def test_match_prefers_the_roll_over_the_tag(self):
        # The reel's other face: a chip UID Spoolman has never seen, on a roll
        # it knows.
        roll = self._roll(132, ["D34E4E39"], "cf34cf1d")
        client, moonraker = self._client([roll, self._roll(163, ["7392020A"], "013d91a7")])
        assert match_spool_for_tag(client, "13f56d32", "CF34CF1D") == (roll, True, None)
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]
        assert moonraker.logger.messages == []

    def test_match_falls_back_to_the_tag(self):
        roll = self._roll(7, ["AABBCCDD"])
        client, moonraker = self._client([roll])
        assert match_spool_for_tag(client, "aabbccdd", "") == (roll, False, None)
        assert moonraker.logger.messages == []

    def test_match_falls_back_when_the_roll_is_unknown(self):
        # The caller stamps the roll on so the other face matches next time.
        roll = self._roll(7, ["AABBCCDD"])
        client, moonraker = self._client([roll])
        assert match_spool_for_tag(client, "AABBCCDD", "deadbeef") == (roll, False, None)
        assert moonraker.logger.messages == []

    def test_match_refuses_an_ambiguous_roll(self):
        # Two records for one roll: the chip UID decides, and the record it
        # could not choose is named so the pair surfaces.
        first = self._roll(124, ["13F56D32"], "cf34cf1d")
        second = self._roll(132, ["D34E4E39"], "cf34cf1d")
        client, moonraker = self._client([first, second])
        assert match_spool_for_tag(client, "D34E4E39", "cf34cf1d") == (second, False, 124)
        assert moonraker.logger.messages == []

    def test_match_with_nothing_to_go_on_is_none(self):
        client, moonraker = self._client([self._roll(7, ["AABBCCDD"], "cf34cf1d")])
        assert match_spool_for_tag(client, "", "") == (None, False, None)
        assert moonraker.logger.messages == []

    def test_match_names_the_duplicate_record_it_walked_past(self):
        # The reel was recorded twice, once per face; the roll id is on one.
        right = self._roll(124, ["13F56D32", "D34E4E39"], "cf34cf1d")
        client, moonraker = self._client([right, self._roll(132, ["D34E4E39"])])
        assert match_spool_for_tag(client, "d34e4e39", "cf34cf1d") == (right, True, 132)
        assert moonraker.logger.messages == []

    def test_an_unanswered_listing_is_no_miss(self):
        client, moonraker = self._client(None)
        with pytest.raises(SpoolmanLookupError):
            match_spool_for_tag(client, "AABBCCDD", "cf34cf1d")
        assert moonraker.logger.messages == []

    def test_native_lookup_answers_without_the_listing(self):
        spool = {"id": 7, "extra": {}, "tags": [{"uid": "AABBCCDD"}]}
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool?tag=AABBCCDD"): [spool], ("GET", "/v1/spool"): [spool]})
        client.native_tags = True
        assert match_spool_for_tag(client, "aa:bb:cc:dd", "") == (spool, False, None)
        assert moonraker.calls == [("GET", "/v1/spool?tag=AABBCCDD", None, False)]
        assert moonraker.logger.messages == []

    def test_native_miss_falls_back_to_card_uids(self):
        roll = self._roll(7, ["AABBCCDD"])
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool?tag=AABBCCDD"): [], ("GET", "/v1/spool"): [roll]})
        client.native_tags = True
        assert match_spool_for_tag(client, "AABBCCDD", "") == (roll, False, None)
        assert moonraker.calls == [("GET", "/v1/spool?tag=AABBCCDD", None, False),
                                   ("GET", "/v1/spool", None, False)]
        assert moonraker.logger.messages == []

    def test_an_unanswered_native_lookup_is_no_miss(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool"): []})
        client.native_tags = True
        with pytest.raises(SpoolmanLookupError):
            match_spool_for_tag(client, "AABBCCDD", "")
        assert moonraker.calls == [("GET", "/v1/spool?tag=AABBCCDD", None, False)]
        assert moonraker.logger.messages == []

    def test_a_uid_spoolman_does_not_take_is_looked_up_in_card_uids(self):
        # A reader's serial, which an older AFC stored there.
        roll = self._roll(7, ["S0395MB251230046650C3"])
        client, moonraker = self._client([roll])
        client.native_tags = True
        assert match_spool_for_tag(client, "S0395MB251230046650C3", "") == (roll, False, None)
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]

    def test_a_roll_id_skips_the_native_lookup(self):
        roll = self._roll(7, ["AABBCCDD"], "cf34cf1d")
        client, moonraker = self._client([roll])
        client.native_tags = True
        assert match_spool_for_tag(client, "AABBCCDD", "cf34cf1d") == (roll, True, None)
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]

    def test_no_chip_uid_skips_the_native_lookup(self):
        client, moonraker = self._client([self._roll(7, ["AABBCCDD"])])
        client.native_tags = True
        assert match_spool_for_tag(client, "", "") == (None, False, None)
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]

    def test_an_older_server_skips_the_native_lookup(self):
        roll = self._roll(7, ["AABBCCDD"])
        client, moonraker = self._client([roll])
        client.native_tags = False
        assert match_spool_for_tag(client, "AABBCCDD", "") == (roll, False, None)
        assert moonraker.calls == [("GET", "/v1/spool", None, False)]

    def test_match_finds_the_one_spool_of_a_tagged_filament(self):
        spool = {"id": 4, "tags": []}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool?tag=CCDD"): [],
            ("GET", "/v1/spool"): [spool],
            ("GET", "/v1/filament?tag=CCDD"): [{"id": 2, "tags": [{"uid": "CCDD"}]}],
            ("GET", "/v1/spool?filament.id=2"): [spool]})
        client.native_tags = True
        assert match_spool_for_tag(client, "CCDD") == (spool, False, None)

    def test_match_ignores_a_tagged_filament_with_two_spools(self):
        spools = [{"id": 4, "tags": []}, {"id": 5, "tags": []}]
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool?tag=CCDD"): [],
            ("GET", "/v1/spool"): spools,
            ("GET", "/v1/filament?tag=CCDD"): [{"id": 2, "tags": [{"uid": "CCDD"}]}],
            ("GET", "/v1/spool?filament.id=2"): spools})
        client.native_tags = True
        assert match_spool_for_tag(client, "CCDD") == (None, False, None)


class TestMergeDuplicateSpool:
    _KEEP = {"id": 10, "used_weight": 100, "filament": {"material": "PLA"},
             "tags": [{"uid": "AA11"}],
             "extra": {"tray_uid": '"cf34"', "card_uids": '"AA11"'}}
    _DUPE = {"id": 20, "used_weight": 40, "filament": {"material": "pla"},
             "tags": [{"uid": "BB22"}], "comment": "bought in May",
             "extra": {"card_uids": '"BB22"'}}

    def _merge(self, keep: Dict[str, Any], dupe: Dict[str, Any],
               **routes: Any) -> Tuple[Any, RfidSpoolmanMoonraker]:
        """
        :param keep: the kept record
        :param dupe: the duplicate record
        :param routes: more routes, keyed "METHOD path"
        :return tuple: (merge result, moonraker)
        """
        released: List[str] = []

        def dupe_now(_body: Any) -> Dict[str, Any]:
            """
            :param _body: the request body (none for a GET)
            :return dict: the duplicate, without the tags already unlinked from it
            """
            tags = [t for t in dupe.get("tags") or [] if t.get("uid") not in released]
            return {**copy.deepcopy(dupe), "tags": tags}

        def unlink(_body: Any) -> None:
            """
            Spoolman's 204 for an unlink, which moonraker's proxy answers as a failure.

            :param _body: the request body (none)
            """
            released.append("BB22")

        answers: Dict[Tuple[str, str], Any] = {
            ("GET", "/v1/spool/10"): keep, ("GET", "/v1/spool/20"): dupe_now,
            ("PATCH", "/v1/spool/10"): {**keep, "merged": True},
            ("PATCH", "/v1/spool/20"): {"id": 20},
            ("DELETE", "/v1/spool/20/tag/BB22"): unlink,
            ("POST", "/v1/spool/10/tag"): {"uid": "BB22"}}
        for key, value in routes.items():
            method, path = key.split(" ", 1)
            answers[(method, path)] = value
        client, moonraker = rfid_spoolman_client(answers)
        return merge_duplicate_spool(client, keep, 20, "cf34", moonraker.logger,
                                     "TEST"), moonraker

    def test_moves_the_tags_keeps_the_larger_used_weight_and_archives(self):
        result, moonraker = self._merge(self._KEEP, self._DUPE)
        assert result["merged"] is True
        # The tag leaves the duplicate before the kept record takes it.
        assert [(m, p) for m, p, _, _ in moonraker.calls if m != "GET"] == [
            ("DELETE", "/v1/spool/20/tag/BB22"), ("PATCH", "/v1/spool/10"),
            ("POST", "/v1/spool/10/tag"), ("PATCH", "/v1/spool/20")]
        # Native links carry the UIDs, so the old card_uids field is emptied.
        assert moonraker.sent("PATCH", "/v1/spool/10") == [
            {"extra": {"tray_uid": '"cf34"', "card_uids": '""'}}]
        assert moonraker.sent("PATCH", "/v1/spool/20") == [
            {"archived": True,
             "comment": "bought in May\nMerged into spool #10 by AFC: the same reel, "
                        "a tag on each side."}]
        assert moonraker.logger.messages == [
            ("info", "TEST: spool #20 was the same physical reel as #10 (a tag on each "
                     "side); merged it into #10 (kept #10's used weight, the larger of "
                     "the two) and archived #20")]

    def test_takes_the_duplicates_used_weight_when_larger(self):
        _, moonraker = self._merge(self._KEEP, {**self._DUPE, "used_weight": 312.5})
        assert moonraker.sent("PATCH", "/v1/spool/10")[0]["used_weight"] == 312.5

    def test_an_archived_duplicate_is_left_alone(self):
        result, moonraker = self._merge(self._KEEP, {**self._DUPE, "archived": True})
        assert result is None
        assert [m for m, _, _, _ in moonraker.calls] == ["GET"]

    def test_a_duplicate_on_another_roll_is_reported_not_merged(self):
        dupe = {**self._DUPE, "extra": {"card_uids": '"BB22"', "tray_uid": '"dd99"'}}
        result, moonraker = self._merge(self._KEEP, dupe)
        assert result is None
        assert [m for m, _, _, _ in moonraker.calls] == ["GET", "GET"]
        assert moonraker.logger.messages == [
            ("warning", "TEST: spool #20 holds a tag of this reel but is recorded against "
                        "roll dd99, not cf34; not merged into #10. One of its tags is on "
                        "the wrong spool.")]

    def test_a_duplicate_of_another_material_is_reported_not_merged(self):
        result, moonraker = self._merge(self._KEEP,
                                        {**self._DUPE, "filament": {"material": "PETG"}})
        assert result is None
        assert [m for m, _, _, _ in moonraker.calls] == ["GET", "GET"]
        assert moonraker.logger.messages == [
            ("warning", "TEST: spool #20 (petg) holds a tag of this reel but #10 is pla; "
                        "not merged. One of them is on the wrong filament.")]

    def test_a_failed_update_does_not_archive_the_duplicate(self):
        result, moonraker = self._merge(self._KEEP, self._DUPE,
                                        **{"PATCH /v1/spool/10": None})
        assert result is None
        assert moonraker.sent("PATCH", "/v1/spool/20") == []
        assert moonraker.logger.messages == [
            ("error", 'Spoolman PATCH /v1/spool/10 failed; request body: {"extra": '
                      '{"tray_uid": "\\"cf34\\"", "card_uids": "\\"\\""}}'),
            ("warning", "TEST: merging spool #20 into #10 failed while updating #10; it is "
                        "tried again on the next read of this reel")]

    def test_an_older_server_merges_card_uids_as_before(self):
        keep = {"id": 10, "used_weight": 1, "filament": {"material": "PLA"},
                "extra": {"card_uids": '"AA11"'}}
        dupe = {"id": 20, "used_weight": 1, "filament": {"material": "PLA"},
                "extra": {"card_uids": '"BB22"'}}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/10"): keep, ("GET", "/v1/spool/20"): dupe,
            ("PATCH", "/v1/spool/10"): {"id": 10}, ("PATCH", "/v1/spool/20"): {"id": 20}})
        merge_duplicate_spool(client, keep, 20, "cf34", moonraker.logger, "TEST")
        # No POST or DELETE: an older server has no tags to link.
        assert moonraker.calls == [
            ("GET", "/v1/spool/20", None, True), ("GET", "/v1/spool/10", None, True),
            ("PATCH", "/v1/spool/10",
             {"extra": {"card_uids": '"AA11,BB22"', "tray_uid": '"cf34"'}}, True),
            ("PATCH", "/v1/spool/20",
             {"archived": True,
              "comment": "Merged into spool #10 by AFC: the same reel, a tag on each side."},
             True)]

    def test_a_native_merge_links_card_uids_of_both_records(self):
        keep = {"id": 10, "used_weight": 1, "filament": {"material": "PLA"}, "tags": [],
                "extra": {"card_uids": '"AA11"'}}
        dupe = {"id": 20, "used_weight": 1, "filament": {"material": "PLA"}, "tags": [],
                "extra": {"card_uids": '"BB22"'}}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/10"): keep, ("GET", "/v1/spool/20"): dupe,
            ("PATCH", "/v1/spool/10"): {"id": 10}, ("PATCH", "/v1/spool/20"): {"id": 20},
            ("POST", "/v1/spool/10/tag"): {"uid": "x"}})
        merge_duplicate_spool(client, keep, 20, "cf34", moonraker.logger, "TEST")
        assert moonraker.sent("POST", "/v1/spool/10/tag") == [{"uid": "AA11"}, {"uid": "BB22"}]
        assert moonraker.sent("PATCH", "/v1/spool/10") == [
            {"extra": {"card_uids": '""', "tray_uid": '"cf34"'}}]

    def test_a_failed_update_of_the_kept_record_merges_nothing(self):
        keep = {"id": 10, "used_weight": 1, "filament": {"material": "PLA"},
                "first_used": "2024-03-01", "last_used": "2024-04-01",
                "extra": {"note": '"a"'}}
        dupe = {"id": 20, "used_weight": 5, "filament": {"material": "PLA"},
                "first_used": "2024-01-01", "last_used": "2024-02-01",
                "extra": {"note": '"b"', "other": '"c"'}}
        client, moonraker = rfid_spoolman_client({("GET", "/v1/spool/10"): keep,
                                                  ("GET", "/v1/spool/20"): dupe})
        client.native_tags = False
        assert merge_duplicate_spool(client, keep, 20, "", moonraker.logger, "TEST") is None
        # The kept record's own extra value stays; only the earlier first use moves over.
        assert moonraker.sent("PATCH", "/v1/spool/10") == [
            {"extra": {"note": '"a"', "other": '"c"'}, "used_weight": 5.0,
             "first_used": "2024-01-01"}]
        assert moonraker.sent("PATCH", "/v1/spool/20") == []
        assert moonraker.logger.messages == [
            ("error", 'Spoolman PATCH /v1/spool/10 failed; request body: {"extra": {"note": '
                      '"\\"a\\"", "other": "\\"c\\""}, "used_weight": 5.0, "first_used": '
                      '"2024-01-01"}'),
            ("warning", "TEST: merging spool #20 into #10 failed while updating #10; it is "
                        "tried again on the next read of this reel")]

    def test_records_without_extras_dates_or_uids_merge_plainly(self):
        keep = {"id": 10, "used_weight": 1, "filament": {"material": "PLA"}, "tags": []}
        dupe = {"id": 20, "used_weight": 1, "filament": {"material": "PLA"}, "tags": []}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/10"): keep, ("GET", "/v1/spool/20"): dupe,
            ("PATCH", "/v1/spool/20"): {"id": 20}})
        assert merge_duplicate_spool(client, keep, 20, "", moonraker.logger, "TEST") == keep
        # Nothing to change on the kept record, so it is not patched.
        assert moonraker.sent("PATCH", "/v1/spool/10") == []
        assert moonraker.sent("PATCH", "/v1/spool/20") == [
            {"archived": True,
             "comment": "Merged into spool #10 by AFC: the same reel, a tag on each side."}]

    def test_an_older_server_with_no_uids_writes_no_card_uids(self):
        keep = {"id": 10, "used_weight": 1, "filament": {"material": "PLA"}}
        dupe = {"id": 20, "used_weight": 1, "filament": {"material": "PLA"},
                "last_used": "2024-02-01"}
        client, moonraker = rfid_spoolman_client({
            ("GET", "/v1/spool/10"): keep, ("GET", "/v1/spool/20"): dupe,
            ("PATCH", "/v1/spool/10"): {"id": 10}, ("PATCH", "/v1/spool/20"): {"id": 20}})
        client.native_tags = False
        merge_duplicate_spool(client, keep, 20, "", moonraker.logger, "TEST")
        assert moonraker.sent("PATCH", "/v1/spool/10") == [{"last_used": "2024-02-01"}]

    def test_a_failed_archive_is_reported(self):
        result, moonraker = self._merge(self._KEEP, self._DUPE,
                                        **{"PATCH /v1/spool/20": None})
        assert result is not None
        assert moonraker.logger.messages == [
            ("error", 'Spoolman PATCH /v1/spool/20 failed; request body: {"archived": true, '
                      '"comment": "bought in May\\nMerged into spool #10 by AFC: the same '
                      'reel, a tag on each side."}'),
            ("warning", "TEST: spool #20 was merged into #10 but archiving it failed; "
                        "archive it in Spoolman"),
            ("info", "TEST: spool #20 was the same physical reel as #10 (a tag on each "
                     "side); merged it into #10 (kept #10's used weight, the larger of the "
                     "two) and archived #20")]


class TestScanReader:
    def test_host_and_lane_name_the_reader(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "lava")
        assert scan_reader("lane4") == ("afc-lava-lane4", "lava lane4")

    def test_characters_spoolman_refuses_become_dashes(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "my pi!")
        assert scan_reader("lane 4") == ("afc-my-pi--lane-4", "my-pi- lane 4")

    def test_blank_names_get_defaults(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "")
        assert scan_reader("") == ("afc-printer-lane", "printer ")

    def test_long_names_are_cut_to_64(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "h" * 80)
        rid, name = scan_reader("lane1")
        assert (rid, name) == (("afc-" + "h" * 80)[:64], ("h" * 80)[:64])


class TestReportTagScan:
    class _Client:
        """SpoolmanClient's report_scan, recorded."""

        def __init__(self) -> None:
            """Start with no reports."""
            self.reports: List[Tuple[Any, ...]] = []

        def report_scan(self, reader_id: str, uid: Any, name: Any, fmt: Any) -> None:
            """Record one report."""
            self.reports.append((reader_id, uid, name, fmt))

    def test_reports_as_the_lane_reader(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "lava")
        client = self._Client()
        report_tag_scan(client, "lane11", "AABB", "bambu")
        assert client.reports == [("afc-lava-lane11", "AABB", "lava lane11", "bambu")]

    def test_no_client_does_nothing(self):
        assert report_tag_scan(None, "lane1", "AABB") is None


class TestReportLaneScan:
    class _Lane:
        """An AFC lane's name."""

        def __init__(self, name: str) -> None:
            """:param name: lane name"""
            self.name = name

    def test_reports_the_lane_with_the_chip_format(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "lava")
        client, moonraker = rfid_spoolman_client()
        client.native_tags = True
        monkeypatch.setattr(AFC_RFID, "_cached_spoolman_client", lambda afc: client)
        _report_lane_scan(object(), self._Lane("lane4"),
                          {"uid": "AABB", "tag_type": "MifareClassic1k"})
        assert moonraker.sent("POST", "/v1/tag/scan") == [
            {"uid": "AABB", "reader_id": "afc-lava-lane4", "name": "lava lane4",
             "format": "mifare_classic"}]

    def test_an_unknown_chip_family_has_no_format(self, monkeypatch):
        monkeypatch.setattr(AFC_RFID.socket, "gethostname", lambda: "lava")
        client, moonraker = rfid_spoolman_client()
        client.native_tags = True
        monkeypatch.setattr(AFC_RFID, "_cached_spoolman_client", lambda afc: client)
        _report_lane_scan(object(), self._Lane("lane4"), {"uid": "AABB"})
        assert moonraker.sent("POST", "/v1/tag/scan") == [
            {"uid": "AABB", "reader_id": "afc-lava-lane4", "name": "lava lane4"}]


class TestCachedSpoolmanClient:
    class _AFC:
        """The AFC core object, with only its moonraker."""

        def __init__(self, moonraker: Any) -> None:
            """
            :param moonraker: AFC_moonraker, or None when it is not loaded
            """
            self.moonraker = moonraker

    def test_no_afc_gives_no_client(self):
        assert _cached_spoolman_client(None) is None

    def test_an_afc_without_moonraker_gives_no_client(self):
        afc = self._AFC(None)
        assert _cached_spoolman_client(afc) is None
        assert vars(afc) == {"moonraker": None}

    def test_one_client_is_built_and_shared_per_moonraker(self):
        moonraker = RfidSpoolmanMoonraker()
        afc = self._AFC(moonraker)
        client = _cached_spoolman_client(afc)
        assert isinstance(client, SpoolmanClient)
        assert client._mr is moonraker
        assert _cached_spoolman_client(self._AFC(moonraker)) is client
        assert vars(afc) == {"moonraker": moonraker}

    def test_a_restart_gets_a_client_for_its_new_moonraker(self):
        old = _cached_spoolman_client(self._AFC(RfidSpoolmanMoonraker()))
        moonraker = RfidSpoolmanMoonraker()
        client = _cached_spoolman_client(self._AFC(moonraker))
        assert client is not old
        assert client._mr is moonraker


class TestDensityForMaterial:
    def test_density_known_materials(self):
        assert density_for_material("PLA") == 1.24
        assert density_for_material("PETG") == 1.27
        assert density_for_material("abs") == 1.04

    def test_density_separator_and_case_insensitive(self):
        for spelling in ("PLA-CF", "pla cf", "pla_cf", "PLA/CF"):
            assert density_for_material(spelling) == 1.30, spelling

    def test_density_prefix_fallback(self):
        # Longest matching base first: "PETG..." is petg, not pet.
        assert density_for_material("PETG Translucent") == 1.27
        assert density_for_material("ABS-CF Pro") == 1.13
        assert density_for_material("PLA Silk Rainbow") == 1.24

    def test_density_unknown_defaults_to_pla(self):
        assert density_for_material("unobtainium") == 1.24
        assert density_for_material("") == 1.24
        assert density_for_material(None) == 1.24

    def test_a_matte_still_reads_as_pla_until_one_is_measured(self):
        # A single-reel 1.32 was tried and withdrawn; pinned so the next change
        # is deliberate.
        assert density_for_material("PLA Matte") == 1.24
        assert density_for_material("PLA") == 1.24
        assert density_for_material("PLA Basic") == 1.24


class TestBambuMultiColor:
    _DAWN = BAMBU_MULTI_COLORS["A05-M8"]
    _SOUTH_BEACH = BAMBU_MULTI_COLORS["A05-M1"]

    def test_the_variant_id_names_the_entry(self):
        assert bambu_multi_color({"variant_id": "A05-M8"}) == (
            "longitudinal", ("ec984c", "6cd4bc", "a66eb9", "d87694"))
        assert bambu_multi_color({"variant_id": "a05-t1"}) == (
            "coaxial", ("ff9425", "c16784"))

    def test_a_bay_record_carries_the_variant_id_as_its_sku(self):
        assert bambu_multi_color({"sku": "A00-M7"}) == BAMBU_MULTI_COLORS["A00-M7"]

    def test_a_single_color_variant_has_no_entry(self):
        # PLA Basic Gray, as a real tag spells it.
        assert bambu_multi_color({"variant_id": "A00-D00", "material_id": "GFA00",
                                  "multi_color": ["8e9089"]}) is None
        assert bambu_multi_color({"sku": "A00-D00", "color": "8E9089"}) is None

    def test_a_longer_color_code_is_found_by_its_first_color(self):
        # Some tags spell the code with an extra digit: the material and first color still match.
        assert bambu_multi_color({"variant_id": "A00-M00", "multi_color": ["9cdbd9"]}) == (
            BAMBU_MULTI_COLORS["A00-M0"])
        assert bambu_multi_color({"sku": "A05-M80", "color": "EC984C"}) == self._DAWN

    def test_the_material_id_and_first_color_find_the_entry(self):
        assert bambu_multi_color({"material_id": "GFA05",
                                  "multi_color": ["F772A4", "00918b"]}) == self._SOUTH_BEACH
        # A Bambu bay's record: the GF code as its sku, one color.
        assert bambu_multi_color({"sku": "GFA05", "color": "EC984C"}) == self._DAWN

    def test_a_black_first_color_finds_its_entry(self):
        assert bambu_multi_color({"sku": "GFA05", "color": None, "color_black": True}) == (
            BAMBU_MULTI_COLORS["A05-T5"])

    def test_a_shared_first_color_gives_the_direction_only(self):
        # Midnight Blaze and Neon City both start 0047bb.
        assert bambu_multi_color({"sku": "GFA05", "color": "0047BB"}) == ("coaxial", ())

    def test_another_material_or_color_has_no_entry(self):
        assert bambu_multi_color({"sku": "GFA00", "color": "F772A4"}) is None
        assert bambu_multi_color({"sku": "GFA05", "color": "123456"}) is None
        assert bambu_multi_color({"sku": "GFA05"}) is None
        assert bambu_multi_color({"color": "F772A4"}) is None
        assert bambu_multi_color(None) is None

    def test_only_a_bambu_tag_is_looked_up(self):
        assert bambu_multi_color({"brand": "Bambu Lab", "variant_id": "A05-M1"}) == (
            self._SOUTH_BEACH)
        assert bambu_multi_color({"brand": "Elegoo", "variant_id": "A05-M1"}) is None
        assert bambu_multi_color({"brand": "Elegoo", "material_id": "GFA05",
                                  "multi_color": ["f772a4"]}) is None


class TestMultiColorDirection:
    def test_bambu_list_beats_the_silk_name(self):
        # Silk gradients: the old silk rule took them as coaxial.
        for variant in ("A05-M1", "A05-M4", "A05-M8"):
            assert multi_color_direction({"variant_id": variant, "material": "PLA",
                                          "sub_type": "Silk"}) == "longitudinal"
        assert multi_color_direction({"sku": "GFA05", "color": "0047BB",
                                      "sub_type": "Silk"}) == "coaxial"

    def test_a_direction_from_spoolmandb_is_used(self):
        assert multi_color_direction({"brand": "Elegoo", "sub_type": "Silk",
                                      "multi_color_direction": "longitudinal"}) == (
            "longitudinal")
        assert multi_color_direction({"brand": "Elegoo", "sub_type": "Basic",
                                      "multi_color_direction": "coaxial"}) == "coaxial"

    def test_an_unlisted_bambu_code_goes_by_its_letter(self):
        assert multi_color_direction({"variant_id": "A00-M9", "sub_type": "Silk"}) == (
            "longitudinal")
        assert multi_color_direction({"variant_id": "A05-T8"}) == "coaxial"

    def test_without_any_of_those_silk_is_coaxial(self):
        assert multi_color_direction({"brand": "Elegoo", "sub_type": "PLA Silk+"}) == "coaxial"
        assert multi_color_direction({"brand": "Elegoo", "sub_type": "PLA"}) == "longitudinal"
        assert multi_color_direction(None) == "longitudinal"


class TestSpoolmandbMultiColorDirection:
    _PATH = "/v1/external/filament/search?query=Elegoo%20PLA&limit=100"
    _RAINBOW = {"id": "elegoo_pla_rainbow", "color_hexes": ["FF0000", "00FF00", "0000FF"],
                "multi_color_direction": "longitudinal"}
    _DUAL = {"id": "elegoo_pla_silk_dual", "color_hexes": ["FF0000", "00FF00"],
             "multi_color_direction": "coaxial"}
    _TAG = {"brand": "Elegoo", "material": "PLA", "multi_color": ["ff0000", "#0000ff"]}

    def test_the_filament_holding_every_tag_color_gives_the_direction(self):
        client, moonraker = rfid_spoolman_client({("GET", self._PATH): [
            self._DUAL, self._RAINBOW, {"color_hex": "FF0000"}]})
        assert spoolmandb_multi_color_direction(client, self._TAG) == "longitudinal"
        assert moonraker.calls == [("GET", self._PATH, None, False)]

    def test_filaments_that_disagree_give_nothing(self):
        client, _ = rfid_spoolman_client({("GET", self._PATH): [self._DUAL, self._RAINBOW]})
        tag = dict(self._TAG, multi_color=["ff0000", "00ff00"])
        assert spoolmandb_multi_color_direction(client, tag) is None

    def test_no_matching_filament_gives_nothing(self):
        client, _ = rfid_spoolman_client({("GET", self._PATH): [self._DUAL]})
        assert spoolmandb_multi_color_direction(client, self._TAG) is None

    def test_an_answer_is_asked_once(self):
        client, moonraker = rfid_spoolman_client({("GET", self._PATH): [self._RAINBOW]})
        for _ in range(3):
            assert spoolmandb_multi_color_direction(client, self._TAG) == "longitudinal"
        assert len(moonraker.calls) == 1

    def test_a_failed_search_waits_ten_minutes_before_asking_again(self, monkeypatch):
        # A Spoolman with no internet that never synced its SpoolmanDB copy fails the search.
        clock = [100.0]
        monkeypatch.setattr(time, "monotonic", lambda: clock[0])
        client, moonraker = rfid_spoolman_client()
        assert spoolmandb_multi_color_direction(client, self._TAG) is None
        clock[0] += 599.0
        assert spoolmandb_multi_color_direction(client, self._TAG) is None
        assert len(moonraker.calls) == 1
        moonraker.routes[("GET", self._PATH)] = [self._RAINBOW]
        clock[0] += 1.0
        assert spoolmandb_multi_color_direction(client, self._TAG) == "longitudinal"
        assert len(moonraker.calls) == 2

    def test_older_spoolman_is_never_asked(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/info"): {"version": "0.25.1"}})
        assert client.reachable()
        assert spoolmandb_multi_color_direction(client, self._TAG) is None
        assert moonraker.calls == [("GET", "/v1/info", None, False)]

    def test_nothing_asked_for_a_bambu_or_single_color_or_unknown_material_tag(self):
        client, moonraker = rfid_spoolman_client()
        for tag in (dict(self._TAG, brand=""), dict(self._TAG, brand="Bambu Lab"),
                    dict(self._TAG, multi_color=["ff0000"]), dict(self._TAG, material="")):
            assert spoolmandb_multi_color_direction(client, tag) is None
        assert moonraker.calls == []


class TestBuildFilamentName:
    def test_build_filament_name_full(self):
        assert build_filament_name("Bambu", "PLA", "Basic") == "Bambu PLA Basic"
        assert build_filament_name("Bambu", "PLA", "Matte") == "Bambu PLA Matte"

    def test_build_filament_name_drops_duplicate_material(self):
        # The sub_type already spells out the material, any case.
        assert build_filament_name("Bambu", "PLA", "PLA Basic") == "Bambu PLA Basic"
        assert build_filament_name("Bambu", "pla", "PLA Basic") == "Bambu PLA Basic"

    def test_build_filament_name_skips_empty_parts(self):
        assert build_filament_name("", "PLA", "") == "PLA"
        assert build_filament_name("Bambu", "", "") == "Bambu"
        assert build_filament_name("", "", "Silk") == "Silk"
        assert build_filament_name("", "", "") == ""


class TestMapTagToSlotInfo:
    _DEFAULTS = {"material": "", "color_hex": "", "multi_color": [], "is_dual_color": False,
                 "sku": "", "brand": "", "sub_type": "", "diameter": 1.75,
                 "extruder_temp": None, "bed_temp": None, "mfg_date": "", "uid": "",
                 "weight_g": None}

    def test_map_empty_tag_gives_defaults(self):
        # No optional rich key appears on an empty tag.
        assert map_tag_to_slot_info({}) == self._DEFAULTS

    def test_map_none_tag_gives_defaults(self):
        assert map_tag_to_slot_info(None) == self._DEFAULTS

    def test_map_primary_color_and_opaque_alpha(self):
        info = map_tag_to_slot_info({"filament": {"color_argb": 0xFF12CD56}})
        assert info == {**self._DEFAULTS, "color_hex": "12cd56", "multi_color": ["12cd56"]}

    def test_map_translucent_alpha_surfaced(self):
        info = map_tag_to_slot_info({"filament": {"color_argb": 0x8012CD56}})
        assert info == {**self._DEFAULTS, "color_hex": "12cd56", "multi_color": ["12cd56"],
                        "color_alpha": 128}

    def test_map_colors_argb_dedup_and_none_skip(self):
        info = map_tag_to_slot_info({"filament": {
            "color_argb": 0xFFAA0000,
            "colors_argb": [0xFFAA0000, None, 0xFF00BB00, 0xFFAA0000]}})
        assert info == {**self._DEFAULTS, "color_hex": "aa0000",
                        "multi_color": ["aa0000", "00bb00"], "is_dual_color": True}

    def test_map_temp_midpoint_and_range(self):
        info = map_tag_to_slot_info({"filament": {"hotend_min_c": 210, "hotend_max_c": 231}})
        assert info == {**self._DEFAULTS, "extruder_temp": 220,
                        "extruder_temp_min": 210, "extruder_temp_max": 231}

    def test_map_temp_max_only(self):
        info = map_tag_to_slot_info({"filament": {"hotend_max_c": 240}})
        assert info == {**self._DEFAULTS, "extruder_temp": 240, "extruder_temp_max": 240}

    def test_map_temp_min_only_gives_none_midpoint(self):
        info = map_tag_to_slot_info({"filament": {"hotend_min_c": 200}})
        assert info == {**self._DEFAULTS, "extruder_temp_min": 200}

    def test_map_optional_rich_fields_copied(self):
        fil = {"serial": "S123", "tray_uid": "aa" * 16, "density": 1.24,
               "drying_temp_c": 70, "drying_time_h": 8, "color_count": 2,
               "nozzle_diameter": 0.4, "spool_width_mm": 66.2, "length_m": 330,
               "multi_color_direction": "coaxial"}
        assert map_tag_to_slot_info({"filament": fil}) == {
            **self._DEFAULTS, "serial": "S123", "tray_uid": "aa" * 16, "density": 1.24,
            "drying_temp": 70, "drying_time_h": 8, "color_count": 2,
            "nozzle_diameter": 0.4, "spool_width_mm": 66.2, "length_m": 330,
            "multi_color_direction": "coaxial"}

    def test_map_optional_rich_fields_skip_unset_values(self):
        fil = {"serial": "", "density": None, "drying_temp_c": 0, "length_m": 0}
        assert map_tag_to_slot_info({"filament": fil}) == self._DEFAULTS

    def test_map_tag_type_copied_only_when_set(self):
        assert map_tag_to_slot_info({"uid": "aabb", "tag_type": "MifareClassic1k"}) == {
            **self._DEFAULTS, "uid": "aabb", "tag_type": "MifareClassic1k"}
        assert map_tag_to_slot_info({"uid": "aabb", "tag_type": ""}) == {
            **self._DEFAULTS, "uid": "aabb"}

    def test_map_bambu_codes_and_every_color_of_the_spool(self):
        # A tag holds two colors; Bambu's list gives all four of Dawn Radiance.
        info = map_tag_to_slot_info({"filament": {
            "manufacturer": "Bambu Lab", "variant_id": "A05-M8", "material_id": "GFA05",
            "color_argb": 0xFFEC984C, "colors_argb": [0xFFEC984C, 0xFF6CD4BC]}})
        assert info == {**self._DEFAULTS, "brand": "Bambu Lab", "color_hex": "ec984c",
                        "variant_id": "A05-M8", "material_id": "GFA05",
                        "multi_color": ["ec984c", "6cd4bc", "a66eb9", "d87694"],
                        "is_dual_color": True}

    def test_map_bambu_gradient_read_with_one_color_gets_both(self):
        info = map_tag_to_slot_info({"filament": {
            "manufacturer": "Bambu Lab", "variant_id": "A00-M7", "color_argb": 0xFFE7C1D5}})
        assert (info["multi_color"], info["is_dual_color"]) == (["e7c1d5", "8ec9e9"], True)

    def test_map_single_color_bambu_tag_stays_single(self):
        info = map_tag_to_slot_info({"filament": {
            "manufacturer": "Bambu Lab", "variant_id": "A00-K0", "material_id": "GFA00",
            "color_argb": 0xFF000000}})
        assert (info["multi_color"], info["is_dual_color"]) == (["000000"], False)

    def test_map_brand_from_decode_only(self):
        assert map_tag_to_slot_info({"filament": {"manufacturer": "Elegoo"}}) == {
            **self._DEFAULTS, "brand": "Elegoo"}
        # Never guessed from the tag type: other brands use Classic tags too.
        info = map_tag_to_slot_info({"uid": "aa", "tag_type": "MifareClassic1k"})
        assert info["brand"] == ""


class TestMakeTagRecord:
    def test_record_drops_empty_values(self):
        rec = make_tag_record({"material": "PLA", "sku": "", "bed_temp": None,
                               "multi_color": []}, 100.0)
        assert rec == {"material": "PLA", "decoded": True, "scan_time": 100.0}

    def test_record_decoded_flag_and_time(self):
        assert make_tag_record({"material": "PLA"}, 1234.56789) == {
            "material": "PLA", "decoded": True, "scan_time": 1234.568}
        assert make_tag_record({"material": "PLA"}, 7, decoded=0) == {
            "material": "PLA", "decoded": False, "scan_time": 7.0}

    def test_record_failed_decode_uses_uid_and_type_args(self):
        rec = make_tag_record(None, 5.0, decoded=False, uid="AABB",
                              tag_type="MifareUltralight")
        assert rec == {"uid": "AABB", "tag_type": "MifareUltralight", "decoded": False,
                       "scan_time": 5.0}

    def test_record_slot_info_uid_wins_over_arg(self):
        rec = make_tag_record({"uid": "CCDD", "tag_type": "NTAG215"}, 5.0, uid="AABB",
                              tag_type="MifareClassic1k")
        assert rec == {"uid": "CCDD", "tag_type": "NTAG215", "decoded": True,
                       "scan_time": 5.0}


class TestFormatTagSummary:
    def test_format_tag_summary_full(self):
        summary = format_tag_summary({
            "brand": "Bambu", "material": "PLA", "sub_type": "Basic",
            "color_hex": "00ff00", "extruder_temp": 220, "bed_temp": 60,
        }, "ACE2 RFID: read lane1")
        assert summary == ("ACE2 RFID: read lane1\n"
                           "  Name: Bambu PLA Basic\n"
                           "  Brand: Bambu\n"
                           "  Material: PLA\n"
                           "  Color: #00ff00\n"
                           "  Nozzle temp: 220°C\n"
                           "  Bed temp: 60°C")

    def test_format_tag_summary_dual_color_joins_hex(self):
        summary = format_tag_summary(
            {"brand": "Bambu", "material": "PLA", "color_hex": "111111",
             "multi_color": ["e94b3c", "", "#ffffff"]}, "hdr")
        assert summary == ("hdr\n  Name: Bambu PLA\n  Brand: Bambu\n  Material: PLA\n"
                           "  Color: #e94b3c + #ffffff")

    def test_format_tag_summary_bare_uid_is_header_only(self):
        # A UID-only decode is just the header, so callers can skip it.
        assert format_tag_summary({"uid": "AABBCCDD"}, "hdr") == "hdr"

    def test_format_tag_summary_enriched_fields(self):
        # A matched Spoolman name wins; extras render when present.
        summary = format_tag_summary({
            "brand": "Bambu", "material": "PLA", "sub_type": "Basic",
            "display_name": "My Custom Name", "color_hex": "#00ff00",
            "diameter": 1.75, "remaining_weight": 812.6, "spool_id": 42,
        }, "hdr")
        assert summary == ("hdr\n"
                           "  Name: My Custom Name\n"
                           "  Brand: Bambu\n"
                           "  Material: PLA\n"
                           "  Color: #00ff00\n"
                           "  Diameter: 1.75mm\n"
                           "  Remaining: 813g\n"
                           "  Spoolman ID: 42")

    def test_all_new_lines(self):
        summary = format_tag_summary({
            "brand": "BQ Tech", "material": "PET", "color_hex": "12cd56",
            "diameter": 1.75, "density": 1.24,
            "extruder_temp": 220, "extruder_temp_min": 210,
            "extruder_temp_max": 230, "bed_temp": 60,
            "drying_temp": 70, "drying_time_h": 8,
            "weight_g": 750, "length_m": 330,
            "sku": "AC123", "serial": "S99", "mfg_date": "2024-08-12",
            "uid": "AABBCCDD",
        }, "hdr")
        assert summary.splitlines() == [
            "hdr",
            "  Name: BQ Tech PET",
            "  Brand: BQ Tech",
            "  Material: PET",
            "  Color: #12cd56",
            "  Diameter: 1.75mm",
            "  Density: 1.24g/cm³",
            "  Nozzle temp: 220°C (210-230)",
            "  Bed temp: 60°C",
            "  Drying: 70°C for 8h",
            "  Tag weight: 750g",
            "  Length: 330m",
            "  SKU: AC123",
            "  Serial: S99",
            "  Mfg date: 2024-08-12",
            "  Tag UID: AABBCCDD",
        ]

    def test_temp_line_without_range(self):
        expected = "hdr\n  Name: PLA\n  Material: PLA\n  Nozzle temp: 220°C"
        assert format_tag_summary({"material": "PLA", "extruder_temp": 220}, "hdr") == expected
        # One end of the range alone is not a range.
        assert format_tag_summary({"material": "PLA", "extruder_temp": 220,
                                   "extruder_temp_min": 210}, "hdr") == expected
        assert format_tag_summary({"material": "PLA", "extruder_temp": 220,
                                   "extruder_temp_max": 230}, "hdr") == expected

    def test_drying_time_only(self):
        summary = format_tag_summary({"material": "PLA", "drying_time_h": 6}, "hdr")
        assert summary == "hdr\n  Name: PLA\n  Material: PLA\n  Drying: ? for 6h"

    def test_drying_temp_only(self):
        summary = format_tag_summary({"material": "PLA", "drying_temp": 55}, "hdr")
        assert summary == "hdr\n  Name: PLA\n  Material: PLA\n  Drying: 55°C"

    def test_uid_shown_only_with_decoded_fields(self):
        with_fields = format_tag_summary({"material": "PLA", "uid": "AABB"}, "hdr")
        assert with_fields == "hdr\n  Name: PLA\n  Material: PLA\n  Tag UID: AABB"
        assert format_tag_summary({"uid": "AABB"}, "hdr") == "hdr"

    def test_new_lines_absent_when_unset(self):
        assert format_tag_summary({"material": "PLA"}, "hdr") == (
            "hdr\n  Name: PLA\n  Material: PLA")


class TestPromptHoldSpool:
    def test_prompt_hold_spool_emits_action_prompt(self):
        out: List[str] = []
        prompt_hold_spool(out.append, "lane1")
        assert out == [
            "// action:prompt_begin RFID Scan",
            "// action:prompt_text Tag detected on lane1, hold the spool at the reader "
            "until the read completes…",
            "// action:prompt_show",
        ]


class TestDismissPrompt:
    def test_dismiss_prompt_emits_prompt_end(self):
        out: List[str] = []
        dismiss_prompt(out.append)
        assert out == ["// action:prompt_end"]


class TestRgbArrayToHex:
    def test_rgb_array_to_hex(self):
        assert rgb_array_to_hex([255, 0, 0]) == "#ff0000"
        assert rgb_array_to_hex((0, 128, 255)) == "#0080ff"
        assert rgb_array_to_hex(["1", "2", "3", 99]) == "#010203"

    def test_rgb_array_to_hex_invalid_input(self):
        assert rgb_array_to_hex(None) == "#000000"
        assert rgb_array_to_hex([255]) == "#000000"
        assert rgb_array_to_hex("FF0000") == "#000000"


class TestLogNewFilament:
    def test_full_breakdown(self):
        logger = AceLogger()
        log_new_filament(logger, "U1 RFID", {"id": 7}, "Bambu", "PLA",
                         "00ff00", 1.75, 220, 60, "SKU9")
        assert logger.messages == [("info", "U1 RFID: created filament #7 in Spoolman:\n"
                                            "  vendor: Bambu\n"
                                            "  material: PLA\n"
                                            "  color: #00ff00\n"
                                            "  diameter: 1.75mm\n"
                                            "  nozzle temp: 220°C\n"
                                            "  bed temp: 60°C\n"
                                            "  SKU: SKU9")]

    def test_minimal_skips_optionals(self):
        logger = AceLogger()
        log_new_filament(logger, "U1 RFID", {}, "", "", "", 1.75, 0, 0)
        assert logger.messages == [("info", "U1 RFID: created filament #? in Spoolman:\n"
                                            "  diameter: 1.75mm")]


class TestLogNewSpool:
    def test_with_spool_weight(self):
        logger = AceLogger()
        log_new_spool(logger, "U1 RFID", {"id": 5}, 1000, spool_weight=250)
        assert logger.messages == [("info", "U1 RFID: created spool #5 in Spoolman:\n"
                                            "  filament weight: 1000g\n"
                                            "  spool weight (tare): 250g\n"
                                            "  remaining: 1000g")]

    def test_without_spool_weight(self):
        logger = AceLogger()
        log_new_spool(logger, "U1 RFID", {}, 900)
        assert logger.messages == [("info", "U1 RFID: created spool #? in Spoolman:\n"
                                            "  filament weight: 900g\n"
                                            "  remaining: 900g")]


class TestGetAutoSpoolmanCreate:
    def test_unit_opts_in(self):
        lane = rfid_lane()
        lane.unit_obj.auto_spoolman_create = True
        assert get_auto_spoolman_create(lane) is True

    def test_extruder_opts_in_when_unit_off(self):
        lane = rfid_lane()
        # The ACE unit has no auto_spoolman_create of its own (commented out upstream)
        assert getattr(lane.unit_obj, "auto_spoolman_create", False) is False
        lane.extruder_obj.auto_spoolman_create = True
        assert get_auto_spoolman_create(lane) is True

    def test_both_present_but_off_returns_default(self):
        lane = rfid_lane()
        lane.extruder_obj.auto_spoolman_create = False
        assert get_auto_spoolman_create(lane, unit_default=True) is True
        assert get_auto_spoolman_create(lane, unit_default=False) is False

    def test_neither_present_returns_default(self):
        lane = rfid_lane()
        lane.unit_obj = None
        lane.extruder_obj = None
        assert get_auto_spoolman_create(lane, unit_default=True) is True
        assert get_auto_spoolman_create(lane) is False


class TestDefaultBedTempForMaterial:
    def test_empty_and_none_return_none(self):
        assert default_bed_temp_for_material("") is None
        assert default_bed_temp_for_material(None) is None

    def test_all_symbols_return_none(self):
        assert default_bed_temp_for_material("!!!") is None

    def test_unknown_material_returns_none(self):
        assert default_bed_temp_for_material("xyz") is None

    def test_bed_temp_defaults(self):
        assert default_bed_temp_for_material("PLA") == 60
        assert default_bed_temp_for_material("ABS") == 95
        assert default_bed_temp_for_material("PLA-CF") == 60
        # Longest key first: "PETG HF" is petg (75), not pet (70).
        assert default_bed_temp_for_material("PETG HF") == 75

    def test_a_name_starting_like_another_material_keeps_its_own_temp(self):
        # PPS and PPA start like PP, and PCTG like PC.
        assert default_bed_temp_for_material("PPS-CF") == 100
        assert default_bed_temp_for_material("PPA-CF") == 100
        assert default_bed_temp_for_material("PCTG") == 70
        assert default_bed_temp_for_material("PP") == 35
        assert default_bed_temp_for_material("PC") == 100


class TestApplyFilamentDefaults:
    # A fresh AFCLane's filament fields, as its __init__ leaves them.
    _FRESH = {"material": None, "color": "", "extruder_temp": None, "bed_temp": None,
              "weight": 0.0, "sub_type": "", "spool_vendor": "", "multi_color": [],
              "color_mode": "", "filament_density": 1.24}

    @staticmethod
    def _state(lane: AFCLane) -> Dict[str, Any]:
        """
        :param lane: the lane
        :return dict: every lane field apply_filament_defaults can set
        """
        return {"material": lane.material, "color": lane.color,
                "extruder_temp": lane.extruder_temp, "bed_temp": lane.bed_temp,
                "weight": lane.weight, "sub_type": lane.sub_type,
                "spool_vendor": lane.spool_vendor, "multi_color": lane.multi_color,
                "color_mode": lane.color_mode, "filament_density": lane.filament_density}

    def test_material_unknown_cleared(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "Unknown"})
        assert self._state(lane) == {**self._FRESH, "weight": 1000}

    def test_material_applied_when_unset(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA"})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 1000}

    def test_material_kept_when_set(self):
        lane = rfid_lane()
        lane.material = "PETG"
        apply_filament_defaults(lane, {"material": "PLA"})
        # The bed default follows the lane's material, not the tag's.
        assert self._state(lane) == {**self._FRESH, "material": "PETG",
                                     "filament_density": 1.23, "bed_temp": 75.0,
                                     "weight": 1000}

    def test_color_hex_gets_hash_prefix(self):
        lane = rfid_lane()
        converter = Recorder(result="#bad000")
        apply_filament_defaults(lane, {"material": "PLA", "color_hex": "00ff00"},
                                color_converter=converter)
        assert converter.calls == []
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "color": "#00ff00",
                                     "bed_temp": 60.0, "weight": 1000}

    def test_color_hex_already_prefixed(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "color_hex": "#abcdef"})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "color": "#abcdef",
                                     "bed_temp": 60.0, "weight": 1000}

    def test_color_from_converter_when_no_hex(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "color": [255, 0, 0]},
                                color_converter=rgb_array_to_hex)
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "color": "#ff0000",
                                     "bed_temp": 60.0, "weight": 1000}

    def test_color_converter_skipped_for_black(self):
        lane = rfid_lane()
        converter = Recorder(result="#bad000")
        apply_filament_defaults(lane, {"material": "PLA", "color": [0, 0, 0]},
                                color_converter=converter)
        apply_filament_defaults(lane, {"material": "PLA"}, color_converter=converter)
        assert converter.calls == []
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 1000}

    def test_extruder_temp_applied_as_float(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "extruder_temp": "220"})
        assert type(lane.extruder_temp) is float
        assert self._state(lane) == {**self._FRESH, "material": "PLA",
                                     "extruder_temp": 220.0, "bed_temp": 60.0,
                                     "weight": 1000}

    def test_extruder_temp_invalid_ignored(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "extruder_temp": "x"})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 1000}

    def test_bed_temp_applied_as_float(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "bed_temp": "65"})
        assert type(lane.bed_temp) is float
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 65.0,
                                     "weight": 1000}

    def test_bed_temp_invalid_then_material_default(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "bed_temp": "x"})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 1000}

    def test_a_zero_temperature_on_the_tag_is_no_temperature(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "extruder_temp": 0, "bed_temp": 0})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 1000}

    def test_bed_default_when_tag_has_none(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "ABS"})
        assert self._state(lane) == {**self._FRESH, "material": "ABS",
                                     "filament_density": 1.04, "bed_temp": 95.0,
                                     "weight": 1000}

    def test_no_bed_default_for_unknown_material(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "xyz"})
        assert self._state(lane) == {**self._FRESH, "material": "xyz", "weight": 1000}

    def test_sub_type_stashed(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "sub_type": "Matte"})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "sub_type": "Matte", "weight": 1000}

    def test_weight_defaulted_when_zero(self):
        lane = rfid_lane()
        assert lane.weight == 0
        apply_filament_defaults(lane, {"material": "PLA"})
        assert lane.weight == 1000

    def test_weight_kept_when_set(self):
        lane = rfid_lane()
        lane.weight = 500
        apply_filament_defaults(lane, {"material": "PLA"})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 500}

    def test_lane_temps_and_color_kept_when_tag_supplies_them(self):
        lane = rfid_lane()
        lane.color, lane.extruder_temp, lane.bed_temp = "#112233", 210.0, 55.0
        apply_filament_defaults(lane, {"material": "PLA", "color_hex": "00ff00",
                                       "extruder_temp": 220, "bed_temp": 65})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "color": "#112233",
                                     "extruder_temp": 210.0, "bed_temp": 55.0,
                                     "weight": 1000}

    def test_afc_defaults_fill_material_and_color(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {}, afc_defaults={"default_material_type": "PLA",
                                                        "default_color": "#123456"})
        # The bed default ran before the AFC default material was filled in.
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "color": "#123456",
                                     "weight": 1000}

    def test_afc_defaults_not_used_when_tag_supplied(self):
        lane = rfid_lane()
        apply_filament_defaults(
            lane, {"material": "PETG", "color_hex": "abcdef"},
            afc_defaults={"default_material_type": "PLA", "default_color": "#123456"})
        assert self._state(lane) == {**self._FRESH, "material": "PETG", "color": "#abcdef",
                                     "filament_density": 1.23, "bed_temp": 75.0,
                                     "weight": 1000}

    def test_afc_defaults_present_but_empty_values(self):
        lane = rfid_lane()
        # None, not the fresh "", so writing the empty default would show.
        lane.color = None
        apply_filament_defaults(lane, {}, afc_defaults={"default_material_type": "",
                                                        "default_color": ""})
        assert self._state(lane) == {**self._FRESH, "color": None, "weight": 1000}

    def test_slot_info_none_only_defaults_weight(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, None)
        assert self._state(lane) == {**self._FRESH, "weight": 1000}

    def test_vendor_applied_when_unset(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"brand": "Elegoo"})
        assert self._state(lane) == {**self._FRESH, "spool_vendor": "Elegoo", "weight": 1000}

    def test_vendor_kept_when_already_set(self):
        lane = rfid_lane()
        lane.spool_vendor = "Existing"
        apply_filament_defaults(lane, {"brand": "Elegoo"})
        assert self._state(lane) == {**self._FRESH, "spool_vendor": "Existing",
                                     "weight": 1000}

    def test_vendor_not_applied_when_tag_has_none(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "PLA", "brand": ""})
        assert self._state(lane) == {**self._FRESH, "material": "PLA", "bed_temp": 60.0,
                                     "weight": 1000}

    def test_multi_color_applied_for_dual(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"multi_color": ["#aa0000", "", "00bb00"]})
        assert self._state(lane) == {**self._FRESH, "multi_color": ["aa0000", "00bb00"],
                                     "color_mode": "gradient", "weight": 1000}

    def test_multi_color_silk_is_coaxial(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"multi_color": ["aa0000", "00bb00"],
                                       "sub_type": "PLA Silk+"})
        assert self._state(lane) == {**self._FRESH, "multi_color": ["aa0000", "00bb00"],
                                     "color_mode": "coaxial", "sub_type": "PLA Silk+",
                                     "weight": 1000}

    def test_multi_color_not_applied_for_single(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"multi_color": ["aa0000"]})
        assert self._state(lane) == {**self._FRESH, "weight": 1000}

    def test_multi_color_kept_when_already_set(self):
        lane = rfid_lane()
        lane.multi_color = ["111111", "222222"]
        apply_filament_defaults(lane, {"multi_color": ["aa0000", "00bb00"]})
        assert self._state(lane) == {**self._FRESH, "multi_color": ["111111", "222222"],
                                     "weight": 1000}

    def test_density_applied_when_tag_carries_one(self):
        lane = rfid_lane()
        apply_filament_defaults(lane, {"material": "ABS", "density": 1.31})
        # The tag's density wins over the one the material setter picked.
        assert self._state(lane) == {**self._FRESH, "material": "ABS",
                                     "filament_density": 1.31, "bed_temp": 95.0,
                                     "weight": 1000}

    def test_density_untouched_without_tag_value(self):
        lane = rfid_lane()
        lane.filament_density = 1.5
        apply_filament_defaults(lane, {"material": "xyz"})
        assert self._state(lane) == {**self._FRESH, "material": "xyz",
                                     "filament_density": 1.5, "weight": 1000}

    def test_density_invalid_value_ignored(self):
        lane = rfid_lane()
        lane.filament_density = 1.5
        apply_filament_defaults(lane, {"density": "junk"})
        assert self._state(lane) == {**self._FRESH, "filament_density": 1.5,
                                     "weight": 1000}


class TestMissingFilamentFields:
    def test_all_empty_filament_filled(self):
        slot = {"material": " PLA ", "diameter": 1.75, "extruder_temp": 220,
                "bed_temp": 60, "sku": " S1 ", "multi_color": ["#00FF00"]}
        assert _missing_filament_fields({}, slot) == {
            "material": "PLA", "density": 1.24, "diameter": 1.75,
            "settings_extruder_temp": 220, "settings_bed_temp": 60,
            "article_number": "S1", "color_hex": "00ff00"}

    def test_nothing_when_all_present(self):
        fil = {"material": "PLA", "density": 1.24, "diameter": 1.75,
               "settings_extruder_temp": 220, "settings_bed_temp": 60,
               "article_number": "S1", "color_hex": "abcdef"}
        slot = {"material": "PETG", "diameter": 2.85, "extruder_temp": 250,
                "bed_temp": 90, "sku": "S2", "multi_color": ["112233"], "density": 1.3}
        assert _missing_filament_fields(fil, slot) == {}

    def test_tag_density_wins_over_table(self):
        # The table says 1.24 for PLA; the tag's own figure replaces it.
        assert _missing_filament_fields({}, {"material": "PLA", "density": 1.31}) == {
            "material": "PLA", "density": 1.31}

    def test_material_density_kept_when_filament_has_one(self):
        assert _missing_filament_fields({"density": 1.0}, {"material": "PLA"}) == {
            "material": "PLA"}

    def test_multi_color_two_hexes(self):
        out = _missing_filament_fields({}, {"multi_color": ["#AA0000", "00bb00"],
                                            "sub_type": "PLA Basic"})
        assert out == {"multi_color_hexes": "aa0000,00bb00",
                       "multi_color_direction": "longitudinal"}

    def test_multi_color_bambu_silk_gradient_is_longitudinal(self):
        out = _missing_filament_fields({}, {"multi_color": ["f772a4", "00918b"],
                                            "sub_type": "Silk", "material_id": "GFA05"})
        assert out == {"multi_color_hexes": "f772a4,00918b",
                       "multi_color_direction": "longitudinal"}

    def test_multi_color_silk_is_coaxial(self):
        out = _missing_filament_fields({}, {"multi_color": ["aa0000", "00bb00"],
                                            "sub_type": "Silk"})
        assert out == {"multi_color_hexes": "aa0000,00bb00",
                       "multi_color_direction": "coaxial"}

    def test_color_skipped_when_filament_has_multi(self):
        out = _missing_filament_fields({"multi_color_hexes": "112233,445566"},
                                       {"multi_color": ["aa0000"]})
        assert out == {}

    def test_color_skipped_when_filament_has_single(self):
        out = _missing_filament_fields({"color_hex": "abcdef"},
                                       {"multi_color": ["aa0000", "00bb00"]})
        assert out == {}

    def test_no_color_when_tag_has_none(self):
        assert _missing_filament_fields({}, {"material": "PLA", "multi_color": [""]}) == {
            "material": "PLA", "density": 1.24}


class TestSyncRfidToSpoolman:
    class _Lane:
        """The lane a sync assigns: AFCLane's name, spool_id and send_lane_data."""

        def __init__(self, name: str = "lane1", spool_id: Any = None) -> None:
            """
            :param name: lane name
            :param spool_id: the spool already on the lane
            """
            self.name = name
            self.spool_id = spool_id
            self.sends = 0

        def send_lane_data(self) -> None:
            """Count the pushes to moonraker's lane data."""
            self.sends += 1

    class _Spool:
        """afc.spool: stages the next spool, or assigns one as set_spoolID does."""

        def __init__(self, refuses: bool = False) -> None:
            """
            :param refuses: leave the lane alone, as for a spool with nothing left on it
            """
            self.next_spool_id: Optional[int] = None
            self.assigned: List[Tuple[str, Any]] = []
            self.gcmds: List[Any] = []
            self._lane_resets: Dict[str, int] = {}
            self._refuses = refuses

        def set_spoolID(self, cur_lane: Any, SpoolID: Any, *, on_done: Callable[[], None],
                        gcmd: Any) -> None:
            """
            :param cur_lane: lane to assign
            :param SpoolID: Spoolman spool id
            :param on_done: called once the lane is settled
            :param gcmd: command context the assignment is run through
            """
            self.gcmds.append(gcmd)
            self.assigned.append((cur_lane.name, SpoolID))
            if not self._refuses:
                cur_lane.spool_id = SpoolID
            on_done()

    class _AFC:
        """The AFC core object as the sync reaches it."""

        def __init__(self, moonraker: Any, spool: Any, spoolman: Any) -> None:
            """
            :param moonraker: AFC_moonraker
            :param spool: afc.spool
            :param spoolman: configured Spoolman URL, None when unset
            """
            self.moonraker = moonraker
            self.spool = spool
            self.spoolman = spoolman

    class _WriteQueue:
        """AFC_moonraker._write_queue: holds jobs until the writer thread runs."""

        def __init__(self) -> None:
            """Start empty."""
            self.items: List[Tuple[Callable[..., None], tuple]] = []

        def put_nowait(self, item: Tuple[Callable[..., None], tuple]) -> None:
            """
            :param item: (function, args)
            """
            self.items.append(item)

        def run(self) -> None:
            """Run the queued jobs, as the writer thread would."""
            items, self.items = self.items, []
            for func, args in items:
                func(*args)

    class _Reactor:
        """Klipper reactor: holds callbacks until the reactor runs them."""

        def __init__(self) -> None:
            """Start empty."""
            self.callbacks: List[Callable[[float], None]] = []

        def register_callback(self, callback: Callable[[float], None]) -> None:
            """
            :param callback: called with the event time
            """
            self.callbacks.append(callback)

        def register_async_callback(self, callback: Callable[[float], None]) -> None:
            """
            :param callback: called with the event time on the reactor
            """
            self.callbacks.append(callback)

        def run(self) -> None:
            """Run the pending callbacks."""
            callbacks, self.callbacks = self.callbacks, []
            for callback in callbacks:
                callback(0.0)

    class _KeywordLogger(AceLogger):
        """AceLogger that also records the keywords each call actually passed."""

        def __init__(self) -> None:
            """Start with no messages."""
            super().__init__()
            self.passed: List[Tuple[str, Dict[str, Any]]] = []

        def info(self, message: str, **kwargs: Any) -> None:
            """
            :param message: finished message
            :param kwargs: the keywords as passed
            """
            self.passed.append(("info", kwargs))
            super().info(message, **kwargs)

        def debug(self, message: str, **kwargs: Any) -> None:
            """
            :param message: finished message
            :param kwargs: the keywords as passed
            """
            self.passed.append(("debug", kwargs))
            super().debug(message, **kwargs)

    _INFO = {("GET", "/v1/info"): {"version": "0.22.1"}}
    _FIELDS = {("GET", "/v1/field/spool"): [{"key": "card_uids"}, {"key": "tray_uid"}],
               ("GET", "/v1/field/filament"): [{"key": "variant"}, {"key": "drying_temp_c"},
                                               {"key": "drying_time_h"}]}
    _FULL_FILAMENT = {"id": 88, "name": "Bambu PLA", "material": "PLA", "density": 1.24,
                      "diameter": 1.75, "settings_extruder_temp": 220,
                      "settings_bed_temp": 60, "color_hex": "00ff00", "article_number": "S1"}
    _FULL_TAG = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                 "extruder_temp": 220, "bed_temp": 60, "sku": "S1",
                 "multi_color": ["00ff00"], "mfg_date": "2024-01"}
    _CREATE_TAG = {"uid": "AABB", "brand": "", "material": "PLA", "color_hex": "00ff00",
                   "diameter": 1.75, "extruder_temp": 220, "bed_temp": 60}
    _BASE_TAG = {"uid": "AABBCCDD", "brand": "BQ Tech", "material": "PLA",
                 "color_hex": "aa0000", "diameter": 1.75}
    # The created-filament log line for _CREATE_TAG.
    _CREATE_TAG_LOG = ("TEST: created filament #99 in Spoolman:\n"
                       "  material: PLA\n"
                       "  color: #00ff00\n"
                       "  diameter: 1.75mm\n"
                       "  nozzle temp: 220°C\n"
                       "  bed temp: 60°C")
    _SPOOL_1000_LOG = ("TEST: created spool #500 in Spoolman:\n"
                       "  filament weight: 1000g\n"
                       "  remaining: 1000g")

    @staticmethod
    def _matched(sid: int, uid: str, remaining: Any,
                 filament: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param sid: spool id
        :param uid: the chip UID in its card_uids
        :param remaining: remaining_weight
        :param filament: the spool's filament record
        :return dict: a Spoolman spool record
        """
        return {"id": sid, "remaining_weight": remaining, "filament": dict(filament),
                "extra": {"card_uids": json.dumps(uid)}}

    def _routes(self, spools: List[Dict[str, Any]], **extra: Any
                ) -> Dict[Tuple[str, str], Any]:
        """
        Spoolman answering: reachable, listing spools, each readable and
        patchable, the extra fields already created.

        :param spools: the spool listing
        :param extra: more routes, keyed "METHOD path"
        :return dict: the routes
        """
        routes: Dict[Tuple[str, str], Any] = {**self._INFO, **self._FIELDS,
                                              ("GET", "/v1/spool"): spools}
        for spool in spools:
            routes[("GET", f"/v1/spool/{spool['id']}")] = spool
            routes[("PATCH", f"/v1/spool/{spool['id']}")] = {"id": spool["id"]}
        for key, value in extra.items():
            method, path = key.split(" ", 1)
            routes[(method, path)] = value
        return routes

    def _create_routes(self, filament: Any, patched: Any = None,
                       spool: Any = None, **extra: Any) -> Dict[Tuple[str, str], Any]:
        """
        Spoolman with no matching spool, creating filament #99 and spool #500.

        :param filament: the POST /v1/filament answer
        :param patched: the PATCH /v1/filament/99 answer
        :param spool: the POST /v1/spool answer, {"id": 500, ...} when None
        :param extra: more routes, keyed "METHOD path"
        :return dict: the routes
        """
        created = spool if spool is not None else {"id": 500, "remaining_weight": 1000}
        routes = self._routes([], **extra)
        routes.setdefault(("POST", "/v1/filament"), filament)
        routes.setdefault(("PATCH", "/v1/filament/99"), patched)
        routes.setdefault(("POST", "/v1/spool"), created)
        routes.setdefault(("GET", "/v1/spool/500"), {"id": 500, "extra": {}})
        routes.setdefault(("PATCH", "/v1/spool/500"), {"id": 500})
        return routes

    @staticmethod
    def _no_filament(name: str, material: str = "PLA") -> Dict[str, Any]:
        """
        :param name: the filament searched for
        :param material: its material
        :return dict: vendor #7 not having it, as an extra for _routes
        """
        return {f"GET /v1/filament?vendor.id=7&name={quote(name)}&material={material}": []}

    def _run(self, slot_info: Any, routes: Dict[Tuple[str, str], Any], *,
             allow_create: Optional[bool] = None, set_next: Optional[bool] = None,
             lane: Any = None, spool: Any = None, spoolman: Any = "http://spoolman:7912",
             reactor: Any = None, queue: Any = None, on_done: Any = None,
             logger: Optional[AceLogger] = None,
             prepare: Optional[Callable[[Any], None]] = None,
             gcmd: Any = "callback", **options: Any) -> Tuple[Any, Any, AceLogger]:
        """
        Run sync_rfid_to_spoolman with one logger shared with moonraker, as AFC's is.

        allow_create and set_next are passed only when given, so a test that
        leaves them out runs on the sync's own defaults.

        :param prepare: called with the AFC object before the sync runs
        :param gcmd: command context passed to the sync
        :param options: more keywords for the sync
        :return tuple: (afc, lane, logger)
        """
        logger = logger if logger is not None else AceLogger()
        moonraker = RfidSpoolmanMoonraker(routes, logger=logger)
        moonraker._write_queue = queue
        afc = self._AFC(moonraker, spool if spool is not None else self._Spool(), spoolman)
        lane = lane if lane is not None else self._Lane()
        flags: Dict[str, Any] = dict(options)
        if allow_create is not None:
            flags["allow_create"] = allow_create
        if set_next is not None:
            flags["set_next"] = set_next
        if prepare is not None:
            prepare(afc)
        sync_rfid_to_spoolman(afc, lane, slot_info, logger, "TEST", reactor=reactor,
                              on_done=on_done, gcmd=gcmd, **flags)
        return afc, lane, logger

    def test_set_next_returns_with_no_spoolman(self):
        slot = {"uid": "AA", "material": "PLA"}
        spool = self._Spool()
        spool.next_spool_id = 5
        afc, lane, logger = self._run(slot, self._routes([]), set_next=True, spoolman=None,
                                      spool=spool)
        assert afc.moonraker.calls == []
        assert spool.next_spool_id == 5
        assert slot == {"uid": "AA", "material": "PLA"}
        assert logger.messages == []
        # No moonraker stops it the same way, before the bed default is written.
        other = self._AFC(None, self._Spool(), "http://spoolman:7912")
        other_logger = AceLogger()
        sync_rfid_to_spoolman(other, self._Lane(), slot, other_logger, "TEST", set_next=True,
                              gcmd="callback")
        assert slot == {"uid": "AA", "material": "PLA"}
        assert other_logger.messages == []

    def test_existing_spool_id_skips(self):
        slot = {"uid": "AA", "material": "PLA", "color_hex": "00ff00"}
        afc, lane, logger = self._run(slot, self._routes([]), lane=self._Lane(spool_id=42))
        assert lane.spool_id == 42
        assert afc.moonraker.calls == []
        # Stopped before the bed temp default is written back into the tag.
        assert slot == {"uid": "AA", "material": "PLA", "color_hex": "00ff00"}
        assert logger.messages == []

    def test_unreachable_logs_and_returns(self):
        slot = {"uid": "AA", "material": "PLA", "color_hex": "00ff00"}
        afc, lane, logger = self._run(slot, {})
        assert afc.moonraker.calls == [("GET", "/v1/info", None, False)]
        assert slot["bed_temp"] == 60
        assert lane.spool_id is None
        assert logger.messages == [
            ("info", "TEST: Spoolman unreachable, using the tag's own values on the lane "
                     "(no Spoolman match this scan)")]

    def test_bed_default_none_not_written(self):
        slot = {"uid": "AABB", "material": "xyz", "color_hex": "00ff00"}
        afc, lane, logger = self._run(slot, self._routes([]), allow_create=False)
        assert slot == {"uid": "AABB", "material": "xyz", "color_hex": "00ff00"}
        assert logger.messages == [
            ("info", "TEST: no Spoolman spool matches UID AABB and auto-create is OFF "
                     "(set auto_spoolman_create: True in the tag reader's section to create one)")]

    def test_no_match_no_uid_on(self):
        slot = {"uid": "", "material": "PLA", "color_hex": "00ff00"}
        afc, lane, logger = self._run(slot, self._routes([]), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert logger.messages == [
            ("info", "TEST: no Spoolman spool matches this tag (no UID) and auto-create "
                     "is ON")]

    def test_incomplete_missing_material_and_color(self):
        slot = {"uid": "AABB", "material": "", "color_hex": ""}
        afc, lane, logger = self._run(slot, self._routes([]), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert logger.messages == [
            ("info", "TEST: incomplete tag decode (missing material, color), applied to "
                     "the lane, not creating a Spoolman entry")]

    def test_incomplete_missing_material_only(self):
        slot = {"uid": "AABB", "material": "", "color_hex": "00ff00"}
        afc, lane, logger = self._run(slot, self._routes([]), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert lane.spool_id is None
        assert logger.messages == [
            ("info", "TEST: incomplete tag decode (missing material), applied to the lane, "
                     "not creating a Spoolman entry")]

    def test_matched_spool_no_backfill_assigns(self):
        matched = self._matched(300, "AABBCCDD", 800, self._FULL_FILAMENT)
        slot = {**self._FULL_TAG, "uid": "AABBCCDD"}
        afc, lane, logger = self._run(slot, self._routes([matched]))
        assert afc.moonraker.calls == [
            ("GET", "/v1/info", None, False),
            ("GET", "/v1/spool", None, False),
            ("GET", "/v1/spool/300", None, True),
            ("GET", "/v1/field/spool", None, False),
            ("GET", "/v1/spool/300", None, True),
            ("PATCH", "/v1/spool/300",
             {"lot_nr": "2024-01", "extra": {"card_uids": '"AABBCCDD"'}}, True)]
        assert afc.spool.assigned == [("lane1", 300)]
        assert lane.spool_id == 300
        assert lane.sends == 1
        # One client for AFC's moonraker, shared.
        assert _cached_spoolman_client(afc)._mr is afc.moonraker
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABBCCDD"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 800g left) assigned to lane1")]

    def test_a_native_server_links_the_tag_with_its_format(self):
        matched = {**self._matched(300, "AABBCCDD", 800, self._FULL_FILAMENT), "tags": []}
        slot = {**self._FULL_TAG, "uid": "AABBCCDD", "tag_type": "MifareUltralight"}
        afc, lane, logger = self._run(slot, self._routes(
            [matched], **{"POST /v1/spool/300/tag": {"uid": "AABBCCDD"},
                          "GET /v1/spool?tag=AABBCCDD&allow_archived=true": [],
                          "GET /v1/filament?tag=AABBCCDD": []}))
        assert afc.moonraker.sent("POST", "/v1/spool/300/tag") == [
            {"uid": "AABBCCDD", "format": "ntag"}]
        # Reported once the bind is settled, as the lane's reader.
        reader_id, name = scan_reader("lane1")
        assert afc.moonraker.sent("POST", "/v1/tag/scan") == [
            {"uid": "AABBCCDD", "reader_id": reader_id, "name": name, "format": "ntag"}]
        assert afc.moonraker.calls[-1][:2] == ("POST", "/v1/tag/scan")
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABBCCDD"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 800g left) assigned to lane1")]

    def test_an_unknown_chip_family_links_without_a_format(self):
        matched = {**self._matched(300, "AABBCCDD", 800, self._FULL_FILAMENT), "tags": []}
        slot = {**self._FULL_TAG, "uid": "AABBCCDD"}
        afc, lane, logger = self._run(slot, self._routes(
            [matched], **{"POST /v1/spool/300/tag": {"uid": "AABBCCDD"},
                          "GET /v1/spool?tag=AABBCCDD&allow_archived=true": [],
                          "GET /v1/filament?tag=AABBCCDD": []}))
        assert afc.moonraker.sent("POST", "/v1/spool/300/tag") == [{"uid": "AABBCCDD"}]
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABBCCDD"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 800g left) assigned to lane1")]

    def test_a_tag_on_a_filament_with_one_spool_matches_it(self):
        spool = {**self._matched(300, "", 800, self._FULL_FILAMENT), "tags": []}
        slot = {**self._FULL_TAG, "uid": "AABBCCDD"}
        fil = {"id": 88, "tags": [{"uid": "AABBCCDD"}]}
        afc, lane, logger = self._run(slot, self._routes(
            [spool], **{"GET /v1/spool?tag=AABBCCDD": [],
                        "GET /v1/filament?tag=AABBCCDD": [fil],
                        "GET /v1/spool?filament.id=88": [spool],
                        "GET /v1/spool?tag=AABBCCDD&allow_archived=true": []}))
        assert lane.spool_id == 300
        # The tag stays on the filament.
        assert afc.moonraker.sent("POST", "/v1/spool/300/tag") == []
        assert logger.messages[0] == ("info", "TEST: matched spool #300 by tag UID AABBCCDD")

    def test_a_tag_on_a_filament_with_several_spools_picks_none(self):
        spools = [{**self._matched(sid, "", 800, self._FULL_FILAMENT), "tags": []}
                  for sid in (300, 301)]
        slot = {**self._FULL_TAG, "uid": "AABBCCDD"}
        fil = {"id": 88, "tags": [{"uid": "AABBCCDD"}]}
        afc, lane, logger = self._run(slot, self._routes(
            spools, **{"GET /v1/spool?tag=AABBCCDD": [],
                       "GET /v1/filament?tag=AABBCCDD": [fil],
                       "GET /v1/spool?filament.id=88": spools}), allow_create=True)
        assert lane.spool_id is None
        assert afc.moonraker.sent("POST", "/v1/spool") == []
        assert logger.messages == [
            ("info", "TEST: tag UID AABBCCDD identifies filament #88, which has 2 spools; "
                     "pick this lane's spool by hand")]

    def test_a_tag_on_a_filament_with_no_spool_creates_one_of_it(self):
        slot = {**self._FULL_TAG, "uid": "AABBCCDD"}
        fil = {"id": 88, "name": "Bambu PLA", "material": "PLA",
               "tags": [{"uid": "AABBCCDD"}]}
        routes = self._routes(
            [], **{"GET /v1/info": {"version": "0.27.1"},
                   "GET /v1/filament?tag=AABBCCDD": [fil],
                   "GET /v1/spool?tag=AABBCCDD": [],
                   "GET /v1/spool?filament.id=88": [],
                   "POST /v1/spool": {"id": 500, "remaining_weight": 1000},
                   "GET /v1/spool/500": {"id": 500, "extra": {}, "tags": []},
                   "GET /v1/spool?tag=AABBCCDD&allow_archived=true": [],
                   "PATCH /v1/spool/500": {"id": 500}})
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert afc.moonraker.sent("POST", "/v1/spool")[0]["filament_id"] == 88
        assert afc.moonraker.sent("POST", "/v1/spool/500/tag") == []
        assert lane.spool_id == 500
        assert logger.messages[0] == (
            "info", "TEST: tag UID AABBCCDD identifies filament #88 (Bambu PLA); new spool "
                    "of it in Spoolman")

    def test_a_bambu_tag_links_with_spoolmans_bambu_format(self):
        matched = {**self._matched(300, "AABBCCDD", 800, self._FULL_FILAMENT), "tags": []}
        slot = {**self._FULL_TAG, "uid": "AABBCCDD", "brand": "Bambu",
                "tag_type": "MifareClassic1k"}
        afc, lane, logger = self._run(slot, self._routes(
            [matched], **{"POST /v1/spool/300/tag": {"uid": "AABBCCDD"},
                          "GET /v1/spool?tag=AABBCCDD&allow_archived=true": [],
                          "GET /v1/filament?tag=AABBCCDD": []}))
        assert afc.moonraker.sent("POST", "/v1/spool/300/tag") == [
            {"uid": "AABBCCDD", "format": "bambu"}]

    def _roll_run(self, record_tray: Optional[str], tag_tray: Optional[str],
                  patch: Any = None) -> Tuple[Any, Any, AceLogger]:
        """
        Match spool #300 by its chip UID, with roll ids on the record and the tag.

        :param record_tray: tray_uid already on the spool record, if any
        :param tag_tray: the tag's tray_uid, if any
        :param patch: the PATCH /v1/spool/300 answer, {"id": 300} when None
        :return tuple: (afc, lane, logger)
        """
        matched = self._matched(300, "AABB", 100, self._FULL_FILAMENT)
        if record_tray is not None:
            matched["extra"]["tray_uid"] = json.dumps(record_tray)
        slot = dict(self._FULL_TAG)
        if tag_tray is not None:
            slot["tray_uid"] = tag_tray
        routes = self._routes([matched])
        if patch is not None:
            routes[("PATCH", "/v1/spool/300")] = patch
        return self._run(slot, routes)

    def test_matched_by_chip_keeps_the_roll_already_recorded(self):
        afc, lane, logger = self._roll_run("cf34cf1d", None)
        # Only the metadata stamp, carrying the recorded roll id through unchanged.
        assert afc.moonraker.sent("PATCH", "/v1/spool/300") == [
            {"lot_nr": "2024-01",
             "extra": {"card_uids": '"AABB"', "tray_uid": '"cf34cf1d"'}}]
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_matched_by_chip_stamps_the_roll_id(self):
        afc, lane, logger = self._roll_run(None, "CF34CF1D")
        # Stamped once while matching; the later metadata stamp leaves it settled.
        assert afc.moonraker.sent("PATCH", "/v1/spool/300") == [
            {"extra": {"card_uids": '"AABB"', "tray_uid": '"cf34cf1d"'}},
            {"lot_nr": "2024-01", "extra": {"card_uids": '"AABB"'}}]
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_matched_by_chip_leaves_a_conflicting_roll_alone(self):
        afc, lane, logger = self._roll_run("aaaa1111", "cf34cf1d")
        assert afc.moonraker.sent("PATCH", "/v1/spool/300") == [
            {"lot_nr": "2024-01",
             "extra": {"card_uids": '"AABB"', "tray_uid": '"aaaa1111"'}}]
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("warning", "TEST: spool #300 is recorded against roll aaaa1111 but this tag "
                        "says cf34cf1d, left alone; one of them is on the wrong spool"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_matched_by_chip_roll_id_write_failure_warns(self):
        def patch(body: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param body: the PATCH body
            :return dict: the patched spool, unless the roll id is in the write
            """
            if "tray_uid" in body.get("extra", {}):
                raise RuntimeError("roll down")
            return {"id": 300}

        afc, lane, logger = self._roll_run(None, "cf34cf1d", patch=patch)
        assert afc.moonraker.sent("PATCH", "/v1/spool/300") == [
            {"extra": {"card_uids": '"AABB"', "tray_uid": '"cf34cf1d"'}},
            {"lot_nr": "2024-01", "extra": {"card_uids": '"AABB"'}}]
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            *fault_lines("TEST: recording the roll id on spool #300 failed (roll down); the tag "
                         "on the other side of this spool will not match it yet"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_matched_spool_backfill_logs(self):
        matched = self._matched(301, "AABB", 250.4,
                                {"id": 88, "name": "Existing", "color_hex": "abcdef"})
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "multi_color": ["00ff00"]}
        afc, lane, logger = self._run(slot, self._routes([matched]))
        # The bed temp default written into the tag is backfilled too.
        assert afc.moonraker.sent("PATCH", "/v1/filament/88") == [
            {"material": "PLA", "density": 1.24, "diameter": 1.75, "settings_bed_temp": 60}]
        assert lane.spool_id == 301
        # The PATCH failed, so only the client's error is logged, no backfill.
        assert logger.messages == [
            ("info", "TEST: matched spool #301 by tag UID AABB"),
            ("error", 'Spoolman PATCH /v1/filament/88 failed; request body: '
                      '{"material": "PLA", "density": 1.24, "diameter": 1.75, '
                      '"settings_bed_temp": 60}'),
            ("info", "TEST: spool #301 ('Existing', #abcdef, 250g left) assigned to lane1")]

    def test_matched_backfill_exception_debug(self):
        matched = self._matched(300, "AABB", 100,
                                {"id": 88, "name": "N", "color_hex": "00ff00"})
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "multi_color": ["00ff00"]}
        routes = self._routes([matched], **{"PATCH /v1/filament/88": RuntimeError("bf fail")})
        afc, lane, logger = self._run(slot, routes)
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("debug", "TEST: filament backfill skipped: bf fail"),
            ("info", "TEST: spool #300 ('N', #00ff00, 100g left) assigned to lane1")]
        assert rfid_traced(logger) == ["TEST: filament backfill skipped: bf fail"]

    def test_metadata_stamp_failure_warns(self):
        matched = self._matched(300, "AABB", 100, self._FULL_FILAMENT)
        routes = self._routes([matched], **{"PATCH /v1/spool/300": RuntimeError("stamp fail")})
        afc, lane, logger = self._run(dict(self._FULL_TAG), routes)
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            *fault_lines("TEST: stamping UID/lot on new spool #300 failed (stamp fail), next "
                         "scan of this tag may not re-match it"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_no_match_no_create_off(self):
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00"}
        # No allow_create passed: the sync's default is not to create.
        afc, lane, logger = self._run(slot, self._routes([]))
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert lane.spool_id is None
        assert logger.messages == [
            ("info", "TEST: no Spoolman spool matches UID AABB and auto-create is OFF "
                     "(set auto_spoolman_create: True in the tag reader's section to create one)")]

    def test_no_match_names_the_option_that_creates_spools(self):
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00"}
        want = [("info", "TEST: no Spoolman spool matches UID AABB and auto-create is OFF "
                         "(set scanner_auto_create: True in the tag reader's section to create "
                         "one)")]
        afc, lane, logger = self._run(dict(slot), self._routes([]),
                                      create_option="scanner_auto_create")
        assert logger.messages == want
        queue, reactor = self._WriteQueue(), self._Reactor()
        afc, lane, logger = self._run(dict(slot), self._routes([]), queue=queue, reactor=reactor,
                                      create_option="scanner_auto_create")
        queue.run()
        reactor.run()
        assert logger.messages == want

    def test_a_new_spool_joins_the_filament_of_its_product_and_color(self):
        slot = {"uid": "AABB", "brand": "Bambu", "material": "PLA", "color_hex": "00ff00",
                "sub_type": "Basic"}
        known = {"id": 42, "name": "Bambu PLA Basic", "material": "PLA", "color_hex": "00FF00",
                 "density": 1.24, "diameter": 1.75, "settings_bed_temp": 60, "weight": 1000,
                 "extra": {"variant": '"Basic"'}}
        other = {**known, "id": 43, "color_hex": "FF0000"}
        routes = self._routes([], **{
            "GET /v1/vendor?name=Bambu": [{"id": 7, "name": "Bambu Lab"}],
            "GET /v1/filament?vendor.id=7&name=Bambu%20PLA%20Basic&material=PLA": [other, known],
            "POST /v1/spool": {"id": 500, "remaining_weight": 1000}})
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert afc.moonraker.sent("POST", "/v1/spool")[0]["filament_id"] == 42
        assert lane.spool_id == 500
        assert logger.messages[0] == (
            "info", "TEST: new spool of filament #42 (Bambu PLA Basic) in Spoolman")

    def test_find_filament_needs_the_same_name_material_and_colors(self):
        listing = [{"id": 1, "name": "Bambu PLA Basic", "material": "PLA", "color_hex": "00FF00"},
                   {"id": 2, "name": "Bambu PLA Basic", "material": "PLA",
                    "multi_color_hexes": "E94B3C,FFFFFF"}]
        path = "/v1/filament?vendor.id=7&name=Bambu%20PLA%20Basic&material=PLA"
        client, moonraker = rfid_spoolman_client({("GET", path): listing})
        assert client.find_filament(7, "Bambu PLA Basic", "PLA", color_hex="#00ff00")["id"] == 1
        assert client.find_filament(7, "Bambu PLA Basic", "PLA",
                                    multi_color_hexes=["e94b3c", "ffffff"])["id"] == 2
        assert client.find_filament(7, "Bambu PLA Basic", "PLA", color_hex="0000FF") is None
        assert client.find_filament(7, "Bambu PLA Basic", "PLA") is None
        assert client.find_filament(None, "Bambu PLA Basic", "PLA", color_hex="00FF00") is None
        assert moonraker.calls == [("GET", path, None, False)] * 4
        assert moonraker.logger.messages == []

    def test_create_filament_failure_warns(self):
        slot = {"uid": "AABB", "brand": "Bambu", "material": "PLA", "color_hex": "00ff00",
                "sub_type": "Basic"}
        routes = self._routes([], **{"GET /v1/vendor?name=Bambu": [{"id": 7, "name": "Bambu"}]},
                              **self._no_filament("Bambu PLA Basic"))
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/spool") == []
        assert lane.spool_id is None
        assert logger.messages == [
            ("error", 'Spoolman POST /v1/filament failed; request body: '
                      '{"name": "Bambu PLA Basic", "vendor_id": 7, "material": "PLA", '
                      '"density": 1.24, "diameter": 1.75, "color_hex": "00ff00", '
                      '"settings_bed_temp": 60, "weight": 1000}'),
            ("warning", "TEST: Spoolman create_filament FAILED for 'Bambu PLA Basic', "
                        "check Spoolman/moonraker")]

    def test_a_gradient_spool_creates_a_gradient_filament(self):
        slot = {"uid": "AABB", "brand": "Bambu", "material": "PLA", "sub_type": "Basic",
                "color_hex": "e7c1d5", "multi_color": ["e7c1d5", "8ec9e9"]}
        routes = self._routes([], **{"GET /v1/vendor?name=Bambu": [{"id": 7, "name": "Bambu"}]},
                              **self._no_filament("Bambu PLA Basic"))
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        body = afc.moonraker.sent("POST", "/v1/filament")[0]
        assert (body["multi_color_hexes"], body["multi_color_direction"]) == (
            "e7c1d5,8ec9e9", "longitudinal")

    def test_another_brands_multi_color_spool_takes_spoolmandbs_direction(self):
        # A silk dual-color with no silk rule to go on: SpoolmanDB says how it runs.
        slot = {"uid": "AABB", "brand": "Elegoo", "material": "PLA", "sub_type": "Silk",
                "color_hex": "ff0000", "multi_color": ["ff0000", "00ff00"]}
        # SpoolmanDB search came with Spoolman 0.26.
        routes = self._routes([], **{
            "GET /v1/info": {"version": "0.26.0"},
            "GET /v1/vendor?name=Elegoo": [{"id": 7, "name": "Elegoo"}],
            "GET /v1/external/filament/search?query=Elegoo%20PLA&limit=100": [
                {"color_hexes": ["FF0000", "00FF00"], "multi_color_direction": "longitudinal"}]},
                              **self._no_filament("Elegoo PLA Silk"))
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        body = afc.moonraker.sent("POST", "/v1/filament")[0]
        assert (body["multi_color_hexes"], body["multi_color_direction"]) == (
            "ff0000,00ff00", "longitudinal")

    def test_a_tag_that_says_how_its_colors_run_is_not_looked_up(self):
        # SpoolmanDB would say longitudinal.
        slot = {"uid": "AABB", "brand": "Elegoo", "material": "PLA", "sub_type": "Basic",
                "color_hex": "ff0000", "multi_color": ["ff0000", "00ff00"],
                "multi_color_direction": "coaxial"}
        search = "/v1/external/filament/search?query=Elegoo%20PLA&limit=100"
        routes = self._routes([], **{
            "GET /v1/info": {"version": "0.26.0"},
            "GET /v1/vendor?name=Elegoo": [{"id": 7, "name": "Elegoo"}],
            f"GET {search}": [
                {"color_hexes": ["FF0000", "00FF00"], "multi_color_direction": "longitudinal"}]},
                              **self._no_filament("Elegoo PLA Basic"))
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        body = afc.moonraker.sent("POST", "/v1/filament")[0]
        assert (body["multi_color_hexes"], body["multi_color_direction"]) == (
            "ff0000,00ff00", "coaxial")
        assert search not in [call[1] for call in afc.moonraker.calls]

    def test_created_filament_no_id_warns(self):
        routes = self._create_routes({"name": "X"})
        afc, lane, logger = self._run(dict(self._CREATE_TAG), routes, allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/spool") == []
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG.replace("#99", "#?")),
            ("warning", "TEST: resolved filament has no id, aborting")]

    def test_create_spool_failure_warns(self):
        # The backfill PATCH fails as well, so no backfill is claimed; the run
        # stops at the spool create.
        routes = self._create_routes({"id": 99, "name": "PLA", "color_hex": "00ff00"})
        routes[("POST", "/v1/spool")] = None
        afc, lane, logger = self._run(dict(self._CREATE_TAG), routes, allow_create=True)
        assert lane.spool_id is None
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG),
            ("error", 'Spoolman PATCH /v1/filament/99 failed; request body: '
                      '{"material": "PLA", "density": 1.24, "diameter": 1.75, '
                      '"settings_extruder_temp": 220, "settings_bed_temp": 60}'),
            ("error", 'Spoolman POST /v1/spool failed; request body: '
                      '{"filament_id": 99, "initial_weight": 1000, "remaining_weight": 1000}'),
            ("warning", "TEST: Spoolman create_spool FAILED for filament #99, check "
                        "Spoolman/moonraker")]

    def test_create_full_path_logs(self):
        slot = {"uid": "AABBCCDD", "brand": "Bambu", "material": "PLA", "sub_type": "Basic",
                "color_hex": "00ff00", "diameter": 1.75, "extruder_temp": 220,
                "bed_temp": 60, "sku": "SKU9", "multi_color": ["00ff00"],
                "mfg_date": "2024-01", "drying_temp": 70, "drying_time_h": 8,
                "weight_g": 750}
        # The backfill PATCH fails, so no backfill is claimed and the created
        # filament is the one kept: its extra is merged into the later writes,
        # each on top of the one before, and its name ends the summary.
        created = {"id": 99, "name": "Bambu PLA Basic", "color_hex": "00ff00",
                   "extra": {"note": '"x"'}}
        routes = self._create_routes(
            created, patched=lambda body: {**created, **body} if "extra" in body else None,
            spool={"id": 500, "remaining_weight": 750.0},
            **{"GET /v1/vendor?name=Bambu": [{"id": 7, "name": "Bambu"}]},
            **self._no_filament("Bambu PLA Basic"))
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.calls == [
            ("GET", "/v1/info", None, False),
            ("GET", "/v1/spool", None, False),
            ("GET", "/v1/vendor?name=Bambu", None, False),
            ("GET", "/v1/filament?vendor.id=7&name=Bambu%20PLA%20Basic&material=PLA", None, False),
            ("POST", "/v1/filament",
             {"name": "Bambu PLA Basic", "vendor_id": 7, "material": "PLA", "density": 1.24,
              "diameter": 1.75, "color_hex": "00ff00", "settings_extruder_temp": 220,
              "settings_bed_temp": 60, "weight": 750.0, "article_number": "SKU9"}, True),
            ("PATCH", "/v1/filament/99",
             {"material": "PLA", "density": 1.24, "diameter": 1.75,
              "settings_extruder_temp": 220, "settings_bed_temp": 60,
              "article_number": "SKU9"}, True),
            ("GET", "/v1/field/filament", None, False),
            ("PATCH", "/v1/filament/99",
             {"extra": {"note": '"x"', "variant": '"Basic"'}}, True),
            ("GET", "/v1/field/filament", None, False),
            ("PATCH", "/v1/filament/99",
             {"extra": {"note": '"x"', "variant": '"Basic"', "drying_temp_c": "70",
                        "drying_time_h": "8"}}, True),
            ("POST", "/v1/spool",
             {"filament_id": 99, "initial_weight": 750.0, "remaining_weight": 750.0}, True),
            ("GET", "/v1/spool/500", None, True),
            ("GET", "/v1/field/spool", None, False),
            ("GET", "/v1/spool/500", None, True),
            ("PATCH", "/v1/spool/500",
             {"lot_nr": "2024-01", "extra": {"card_uids": '"AABBCCDD"'}}, True)]
        assert lane.spool_id == 500
        assert logger.messages == [
            ("info", "TEST: created filament #99 in Spoolman:\n"
                     "  vendor: Bambu\n"
                     "  material: PLA\n"
                     "  color: #00ff00\n"
                     "  diameter: 1.75mm\n"
                     "  nozzle temp: 220°C\n"
                     "  bed temp: 60°C\n"
                     "  SKU: SKU9"),
            ("error", 'Spoolman PATCH /v1/filament/99 failed; request body: '
                      '{"material": "PLA", "density": 1.24, "diameter": 1.75, '
                      '"settings_extruder_temp": 220, "settings_bed_temp": 60, '
                      '"article_number": "SKU9"}'),
            ("info", "TEST: created spool #500 in Spoolman:\n"
                     "  filament weight: 750.0g\n"
                     "  remaining: 750.0g"),
            ("info", "TEST: spool #500 ('Bambu PLA Basic', #00ff00, 750g left) assigned to "
                     "lane1")]

    def test_create_variant_and_drying_exceptions_debug(self):
        slot = {**self._CREATE_TAG, "sub_type": "Basic", "drying_temp": 70,
                "drying_time_h": 8}
        routes = self._create_routes(
            {"id": 99, "name": "PLA", "color_hex": "00ff00"},
            patched={"id": 99, "name": "PLA", "color_hex": "00ff00"},
            **{"GET /v1/field/filament": RuntimeError("x")})
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert lane.spool_id == 500
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG),
            ("info", "TEST: backfilled density, diameter, material, settings_bed_temp, "
                     "settings_extruder_temp on filament #99"),
            ("debug", "TEST: filament variant write skipped: x"),
            ("debug", "TEST: filament drying write skipped: x"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('PLA', #00ff00, 1000g left) assigned to lane1")]
        assert rfid_traced(logger) == ["TEST: filament variant write skipped: x",
                                        "TEST: filament drying write skipped: x"]

    def test_set_next_stages_spool_id(self):
        slot = dict(self._CREATE_TAG)
        routes = self._create_routes({"id": 99, "name": "PLA", "color_hex": "00ff00"},
                                     patched={"id": 99, "name": "PLA", "color_hex": "00ff00"})
        afc, lane, logger = self._run(slot, routes, set_next=True,
                                      lane=self._Lane(spool_id=42), allow_create=True)
        assert afc.spool.next_spool_id == 500
        assert afc.spool.assigned == []
        assert lane.spool_id == 42
        assert lane.sends == 0
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG),
            ("info", "TEST: backfilled density, diameter, material, settings_bed_temp, "
                     "settings_extruder_temp on filament #99"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('PLA', #00ff00, 1000g left) staged as next_spool_id")]

    def test_matched_backfill_updated_dict_replaces_filament(self):
        matched = self._matched(300, "AABB", 100, {"id": 88})
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "multi_color": ["00ff00"]}
        routes = self._routes([matched], **{
            "PATCH /v1/filament/88": {"id": 88, "name": "Updated", "color_hex": "112233"}})
        afc, lane, logger = self._run(slot, routes)
        # The PATCH answer replaces the filament, so the summary uses it.
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: backfilled color_hex, density, diameter, material, "
                     "settings_bed_temp on filament #88"),
            ("info", "TEST: spool #300 ('Updated', #112233, 100g left) assigned to lane1")]

    def test_create_backfill_updated_dict_replaces_filament(self):
        routes = self._create_routes({"id": 99, "name": "Init", "color_hex": "00ff00"},
                                     patched={"id": 99, "name": "Patched",
                                              "color_hex": "#00ff00 "})
        afc, lane, logger = self._run(dict(self._CREATE_TAG), routes, allow_create=True)
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG),
            ("info", "TEST: backfilled density, diameter, material, settings_bed_temp, "
                     "settings_extruder_temp on filament #99"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('Patched', #00ff00, 1000g left) assigned to lane1")]

    def test_create_backfill_exception_debug(self):
        routes = self._create_routes({"id": 99, "name": "PLA", "color_hex": "00ff00"},
                                     patched=RuntimeError("bf"))
        afc, lane, logger = self._run(dict(self._CREATE_TAG), routes, allow_create=True)
        assert lane.spool_id == 500
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG),
            ("debug", "TEST: filament backfill skipped: bf"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('PLA', #00ff00, 1000g left) assigned to lane1")]
        assert rfid_traced(logger) == ["TEST: filament backfill skipped: bf"]

    def test_create_no_backfill_when_complete(self):
        routes = self._create_routes({**self._FULL_FILAMENT, "id": 99, "name": "Full"})
        slot = {**self._CREATE_TAG, "sku": "S1", "multi_color": ["00ff00"]}
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.sent("PATCH", "/v1/filament/99") == []
        assert logger.messages == [
            ("info", self._CREATE_TAG_LOG + "\n  SKU: S1"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('Full', #00ff00, 1000g left) assigned to lane1")]

    def test_create_vendor_lookup_none_leaves_vendor_id_unset(self):
        slot = {**self._CREATE_TAG, "brand": "Bambu"}
        routes = self._create_routes(
            {"id": 99, "name": "Bambu PLA", "color_hex": "00ff00"},
            patched={"id": 99, "name": "Bambu PLA", "color_hex": "00ff00"},
            **{"GET /v1/vendor?name=Bambu": []})
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [
            {"name": "Bambu PLA", "material": "PLA", "density": 1.24, "diameter": 1.75,
             "color_hex": "00ff00", "settings_extruder_temp": 220, "settings_bed_temp": 60,
             "weight": 1000}]
        assert lane.spool_id == 500
        assert logger.messages == [
            ("error", 'Spoolman POST /v1/vendor failed; request body: {"name": "Bambu"}'),
            ("info", "TEST: created filament #99 in Spoolman:\n"
                     "  vendor: Bambu\n"
                     "  material: PLA\n"
                     "  color: #00ff00\n"
                     "  diameter: 1.75mm\n"
                     "  nozzle temp: 220°C\n"
                     "  bed temp: 60°C"),
            ("info", "TEST: backfilled density, diameter, material, settings_bed_temp, "
                     "settings_extruder_temp on filament #99"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('Bambu PLA', #00ff00, 1000g left) assigned to lane1")]

    def test_a_reel_recorded_twice_is_merged_into_the_roll_match(self):
        # A spool with a tag on each side, one record per chip UID: the roll
        # match picks the right record and the other one is folded into it.
        right = {"id": 124, "remaining_weight": 800, "used_weight": 200,
                 "first_used": "2026-10-02T10:00:00Z", "last_used": "2026-11-01T10:00:00Z",
                 "filament": {"id": 88, "name": "Bambu PLA Matte", "material": "PLA",
                              "density": 1.24, "diameter": 1.75, "color_hex": "757575",
                              "settings_bed_temp": 55},
                 "extra": {"tray_uid": '"cf34cf1d"', "card_uids": '"D34E4E39"'}}
        duplicate = {"id": 132, "remaining_weight": 650, "used_weight": 350,
                     "first_used": "2026-09-20T10:00:00Z", "last_used": "2026-10-20T10:00:00Z",
                     "location": "Shelf 2", "filament": {"id": 88, "material": "PLA"},
                     "extra": {"card_uids": '"13F56D32"', "flow_k": "0.021"}}
        merged = {**right, "used_weight": 350, "remaining_weight": 650,
                  "extra": {"tray_uid": '"cf34cf1d"', "card_uids": '"13F56D32,D34E4E39"',
                            "flow_k": "0.021"}}
        slot = {"uid": "13F56D32", "tray_uid": "cf34cf1d", "material": "PLA",
                "color_hex": "757575", "diameter": 1.75}
        routes = self._routes([right, duplicate])
        routes[("PATCH", "/v1/spool/124")] = merged
        afc, lane, logger = self._run(slot, routes, lane=self._Lane("lane14"))
        assert lane.spool_id == 124
        # The kept record takes the other's chip UID and extras, the larger
        # used weight, the earlier first use and its missing location.
        assert afc.moonraker.sent("PATCH", "/v1/spool/124")[0] == {
            "extra": {"tray_uid": '"cf34cf1d"', "card_uids": '"13F56D32,D34E4E39"',
                      "flow_k": "0.021"},
            "used_weight": 350.0, "location": "Shelf 2",
            "first_used": "2026-09-20T10:00:00Z"}
        assert afc.moonraker.sent("PATCH", "/v1/spool/132") == [
            {"archived": True,
             "comment": "Merged into spool #124 by AFC: the same reel, a tag on each side."}]
        assert logger.messages == [
            ("info", "TEST: spool #132 was the same physical reel as #124 (a tag on each "
                     "side); merged it into #124 (used weight 350 g from #132, the larger "
                     "of the two) and archived #132"),
            ("info", "TEST: matched spool #124 by tray UID cf34cf1d"),
            ("info", "TEST: spool #124 ('Bambu PLA Matte', #757575, 650g left) assigned to "
                     "lane14")]

    def test_sync_refuses_incomplete_decode(self):
        slot = {"uid": "AABBCCDD", "brand": "Bambu", "material": "PLA", "color_hex": "",
                "sub_type": "Basic"}
        afc, lane, logger = self._run(slot, self._routes([]), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert afc.moonraker.sent("POST", "/v1/spool") == []
        assert logger.messages == [
            ("info", "TEST: incomplete tag decode (missing color), applied to the lane, "
                     "not creating a Spoolman entry")]

    def test_sync_creates_new_filament_for_new_uid(self):
        # An unseen UID always creates a new filament and spool.
        slot = {"uid": "AABBCCDD", "brand": "Bambu", "material": "PLA",
                "color_hex": "ffffff", "sub_type": "Basic"}
        routes = self._create_routes(
            lambda body: {"id": 99, **body},
            patched={"id": 99, "name": "Bambu PLA Basic", "color_hex": "ffffff"},
            **{"GET /v1/vendor?name=Bambu": [{"id": 7, "name": "Bambu"}]},
            **self._no_filament("Bambu PLA Basic"))
        afc, lane, logger = self._run(slot, routes, allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [
            {"name": "Bambu PLA Basic", "vendor_id": 7, "material": "PLA", "density": 1.24,
             "diameter": 1.75, "color_hex": "ffffff", "settings_bed_temp": 60,
             "weight": 1000}]
        assert afc.moonraker.sent("POST", "/v1/spool") == [
            {"filament_id": 99, "initial_weight": 1000, "remaining_weight": 1000}]
        assert lane.spool_id == 500
        assert logger.messages == [
            ("info", "TEST: created filament #99 in Spoolman:\n"
                     "  vendor: Bambu\n"
                     "  material: PLA\n"
                     "  color: #ffffff\n"
                     "  diameter: 1.75mm\n"
                     "  bed temp: 60°C"),
            ("info", self._SPOOL_1000_LOG),
            ("info", "TEST: spool #500 ('Bambu PLA Basic', #ffffff, 1000g left) assigned to "
                     "lane1")]

    def test_sync_no_create_without_uid(self):
        # No tag UID means nothing to re-match on, so nothing is created.
        slot = {"uid": "", "brand": "Bambu", "material": "PLA", "color_hex": "ffffff",
                "sub_type": "Basic"}
        afc, lane, logger = self._run(slot, self._routes([]), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == []
        assert afc.moonraker.sent("POST", "/v1/spool") == []
        assert logger.messages == [
            ("info", "TEST: no Spoolman spool matches this tag (no UID) and auto-create "
                     "is ON")]

    def test_with_a_reactor_the_http_runs_on_the_moonraker_thread(self):
        matched = self._matched(300, "AABB", 100, self._FULL_FILAMENT)
        queue, reactor = self._WriteQueue(), self._Reactor()
        gcmd = MockGCodeCommand()
        afc, lane, logger = self._run(dict(self._FULL_TAG), self._routes([matched]),
                                      reactor=reactor, queue=queue, gcmd=gcmd)
        # Nothing reaches Spoolman during the call itself.
        assert afc.moonraker.calls == []
        assert len(queue.items) == 1
        queue.run()
        assert afc.moonraker.calls == [
            ("GET", "/v1/info", None, False),
            ("GET", "/v1/spool", None, False),
            ("GET", "/v1/spool/300", None, True),
            ("GET", "/v1/field/spool", None, False),
            ("GET", "/v1/spool/300", None, True),
            ("PATCH", "/v1/spool/300",
             {"lot_nr": "2024-01", "extra": {"card_uids": '"AABB"'}}, True)]
        # Neither the lane nor the console is touched off the reactor.
        assert lane.spool_id is None
        assert logger.messages == []
        assert len(reactor.callbacks) == 1
        reactor.run()
        # Run on the sync's defaults: assigned, not staged.
        assert lane.spool_id == 300
        assert afc.spool.next_spool_id is None
        # The caller's command has returned by then, so the reactor assigns as a callback.
        assert afc.spool.gcmds == ["callback"]
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_on_the_moonraker_thread_the_scan_is_reported_there(self):
        matched = {**self._matched(300, "AABB", 100, self._FULL_FILAMENT), "tags": []}
        queue, reactor = self._WriteQueue(), self._Reactor()
        afc, lane, logger = self._run(
            {**self._FULL_TAG, "tag_type": "MifareUltralight"}, self._routes(
                [matched], **{"POST /v1/spool/300/tag": {"uid": "AABB"},
                              "GET /v1/spool?tag=AABB": [],
                              "GET /v1/filament?tag=AABB": []}),
            reactor=reactor, queue=queue)
        assert afc.moonraker.calls == []
        queue.run()
        reader_id, name = scan_reader("lane1")
        assert afc.moonraker.sent("POST", "/v1/tag/scan") == [
            {"uid": "AABB", "reader_id": reader_id, "name": name, "format": "ntag"}]
        assert afc.moonraker.calls[-1][:2] == ("POST", "/v1/tag/scan")
        reactor.run()
        assert lane.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_without_a_reactor_it_stays_inline(self):
        matched = self._matched(300, "AABB", 100, self._FULL_FILAMENT)
        queue = self._WriteQueue()
        gcmd = MockGCodeCommand()
        afc, lane, logger = self._run(dict(self._FULL_TAG), self._routes([matched]),
                                      queue=queue, gcmd=gcmd)
        assert queue.items == []
        # Run on the sync's defaults: assigned, not staged.
        assert lane.spool_id == 300
        assert afc.spool.next_spool_id is None
        # Inline, the caller's own command context is the one the assignment uses.
        assert afc.spool.gcmds == [gcmd]
        # A reactor without moonraker's writer queue stays inline too.
        other = self._Lane("lane2")
        reactor = self._Reactor()
        afc, other, other_logger = self._run(dict(self._FULL_TAG), self._routes([matched]),
                                             lane=other, reactor=reactor)
        assert reactor.callbacks == []
        assert other.spool_id == 300
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]
        assert other_logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane2")]

    def test_on_done_fires_on_every_path(self):
        # Callers hang their next step off it, so it cannot be skipped.
        seen: List[Tuple[str, Any]] = []
        lane = self._Lane()
        _, _, early_logger = self._run({}, self._routes([]), spoolman=None, lane=lane,
                                       on_done=lambda: seen.append(("early", lane.spool_id)))
        assert seen == [("early", None)]
        assert early_logger.messages == []
        matched = self._matched(300, "AABB", 100, self._FULL_FILAMENT)
        afc, lane, logger = self._run(dict(self._FULL_TAG), self._routes([matched]),
                                      lane=lane,
                                      on_done=lambda: seen.append(("done", lane.spool_id)))
        # It fires once the lane carries the spool.
        assert seen == [("early", None), ("done", 300)]
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to lane1")]

    def test_logging_from_the_thread_is_deferred_to_the_reactor(self):
        # AFC's logger answers the g-code console, which must not happen off
        # the reactor: the worker records and the reactor replays.
        matched = self._matched(300, "AABB", 100,
                                {"id": 88, "name": "N", "color_hex": "00ff00"})
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "multi_color": ["00ff00"]}
        routes = self._routes([matched], **{"PATCH /v1/filament/88": RuntimeError("bf fail")})
        queue, reactor = self._WriteQueue(), self._Reactor()
        logger = self._KeywordLogger()
        afc, lane, _ = self._run(slot, routes, reactor=reactor, queue=queue, logger=logger)
        queue.run()
        assert logger.messages == []
        reactor.run()
        # The thread's lines replay first, then the apply step's.
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("debug", "TEST: filament backfill skipped: bf fail"),
            ("info", "TEST: spool #300 ('N', #00ff00, 100g left) assigned to lane1")]
        # The replay passes the recorded keywords on; the apply step's direct
        # call passes none.
        trace = logger.passed[1][1]["traceback"]
        assert trace.endswith("RuntimeError: bf fail\n")
        assert logger.passed == [("info", {"console_only": False}),
                                 ("debug", {"only_debug": False, "traceback": trace}),
                                 ("info", {})]
        assert lane.spool_id == 300

    def test_a_failed_request_on_the_thread_is_deferred_in_order(self):
        # The client logs a failed PATCH itself; on the worker it must record
        # into the same deferred lines, not reach AFC's logger from the thread.
        matched = self._matched(300, "AABB", 100,
                                {"id": 88, "name": "N", "color_hex": "00ff00"})
        slot = {"uid": "AABB", "material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "multi_color": ["00ff00"]}
        queue, reactor = self._WriteQueue(), self._Reactor()
        afc, lane, logger = self._run(slot, self._routes([matched]), reactor=reactor,
                                      queue=queue)
        queue.run()
        assert logger.messages == []
        reactor.run()
        assert logger.messages == [
            ("info", "TEST: matched spool #300 by tag UID AABB"),
            ("error", 'Spoolman PATCH /v1/filament/88 failed; request body: '
                      '{"material": "PLA", "density": 1.24, "diameter": 1.75, '
                      '"settings_bed_temp": 60}'),
            ("info", "TEST: spool #300 ('N', #00ff00, 100g left) assigned to lane1")]
        # The shared client is back on AFC's logger once the worker is done.
        assert _cached_spoolman_client(afc)._spoolman_proxy("PATCH", "/v1/x") is None
        assert logger.messages[-1] == (
            "error", "Spoolman PATCH /v1/x failed; request body: (none)")
        assert lane.spool_id == 300

    def test_tag_weight_seeds_creation_only(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "weight_g": 750},
                                      self._base_routes(), allow_create=True)
        # The tag's weight is net filament, never the empty spool's tare.
        assert afc.moonraker.sent("POST", "/v1/filament") == [self._base_filament(750.0)]
        assert afc.moonraker.sent("POST", "/v1/spool") == [
            {"filament_id": 99, "initial_weight": 750.0, "remaining_weight": 750.0}]
        assert logger.messages == self._base_logs("750.0", "750")

    def test_no_tag_weight_falls_back_to_1000(self):
        afc, lane, logger = self._run(dict(self._BASE_TAG), self._base_routes(),
                                      allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [self._base_filament(1000)]
        assert afc.moonraker.sent("POST", "/v1/spool") == [
            {"filament_id": 99, "initial_weight": 1000, "remaining_weight": 1000}]
        assert logger.messages == self._base_logs("1000", "1000")

    def test_invalid_tag_weight_falls_back_to_1000(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "weight_g": "junk"},
                                      self._base_routes(), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [self._base_filament(1000)]
        assert logger.messages == self._base_logs("1000", "1000")

    def test_tag_density_wins(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "density": 1.31},
                                      self._base_routes(), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [
            {**self._base_filament(1000), "density": 1.31}]
        assert logger.messages == self._base_logs("1000", "1000")

    def test_material_table_density_without_tag(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "material": "PETG"},
                                      self._base_routes(), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [
            {**self._base_filament(1000), "name": "BQ Tech PETG", "material": "PETG",
             "density": 1.27, "settings_bed_temp": 75}]
        assert logger.messages == [
            ("info", "TEST: created filament #99 in Spoolman:\n"
                     "  vendor: BQ Tech\n"
                     "  material: PETG\n"
                     "  color: #aa0000\n"
                     "  diameter: 1.75mm\n"
                     "  bed temp: 75°C"),
            ("info", "TEST: created spool #500 in Spoolman:\n"
                     "  filament weight: 1000g\n"
                     "  remaining: 1000g"),
            ("info", "TEST: spool #500 ('BQ Tech PETG', #aa0000, 1000g left) assigned to "
                     "lane1")]

    def test_sku_passed_as_article_number(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "sku": " AC123 "},
                                      self._base_routes(), allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [
            {**self._base_filament(1000), "article_number": "AC123"}]
        logs = self._base_logs("1000", "1000")
        logs[0] = ("info", logs[0][1] + "\n  SKU: AC123")
        assert logger.messages == logs

    def test_no_sku_passes_none(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "sku": "  "}, self._base_routes(),
                                      allow_create=True)
        assert afc.moonraker.sent("POST", "/v1/filament") == [
            {"name": "BQ Tech PLA", "vendor_id": 7, "material": "PLA", "density": 1.24,
             "diameter": 1.75, "color_hex": "aa0000", "settings_bed_temp": 60,
             "weight": 1000}]
        assert logger.messages == self._base_logs("1000", "1000")

    def test_drying_written_on_create(self):
        afc, lane, logger = self._run({**self._BASE_TAG, "drying_temp": 70,
                                       "drying_time_h": 8}, self._base_routes(),
                                      allow_create=True)
        assert afc.moonraker.sent("PATCH", "/v1/filament/99") == [
            {"extra": {"drying_temp_c": "70", "drying_time_h": "8"}}]
        assert logger.messages == self._base_logs("1000", "1000")

    def test_no_drying_write_without_values(self):
        hooks, prepare = self._hooked_client("write_filament_drying")
        afc, lane, logger = self._run({**self._BASE_TAG, "drying_temp": 0,
                                       "drying_time_h": None}, self._base_routes(),
                                      allow_create=True, prepare=prepare)
        assert hooks["write_filament_drying"].calls == []
        assert afc.moonraker.sent("PATCH", "/v1/filament/99") == []
        assert afc.moonraker.sent("GET", "/v1/field/filament") == []
        assert logger.messages == self._base_logs("1000", "1000")

    def test_create_without_roll_id_writes_none(self):
        hooks, prepare = self._hooked_client("write_tray_uid")
        afc, lane, logger = self._run(dict(self._BASE_TAG), self._base_routes(),
                                      allow_create=True, prepare=prepare)
        assert hooks["write_tray_uid"].calls == []
        assert afc.moonraker.sent("PATCH", "/v1/spool/500") == [
            {"extra": {"card_uids": '"AABBCCDD"'}}]
        assert logger.messages == self._base_logs("1000", "1000")

    def test_create_stamps_the_roll_id_on_the_new_spool(self):
        routes = self._base_routes()
        # The new spool already carries its chip UID by the time the roll id lands.
        routes[("GET", "/v1/spool/500")] = {"id": 500,
                                            "extra": {"card_uids": '"AABBCCDD"'}}
        afc, lane, logger = self._run({**self._BASE_TAG, "tray_uid": "CF34CF1D"}, routes,
                                      allow_create=True)
        assert afc.moonraker.sent("PATCH", "/v1/spool/500") == [
            {"extra": {"card_uids": '"AABBCCDD"'}},
            {"extra": {"card_uids": '"AABBCCDD"', "tray_uid": '"cf34cf1d"'}}]
        assert lane.spool_id == 500
        assert logger.messages == self._base_logs("1000", "1000")

    @staticmethod
    def _hooked_client(*names: str) -> Tuple[Dict[str, Hook], Callable[[Any], None]]:
        """
        Seed the shared client with a real SpoolmanClient for the AFC's moonraker,
        its named methods wrapped in Hooks, so a test can see whether the sync called them.

        :param names: SpoolmanClient methods to wrap
        :return tuple: (hooks by name, the _run prepare callback)
        """
        hooks: Dict[str, Hook] = {}

        def prepare(afc: Any) -> None:
            """
            :param afc: the AFC object the sync will use
            """
            client = SpoolmanClient(afc.moonraker)
            for name in names:
                hooks[name] = Hook(getattr(client, name))
                setattr(client, name, hooks[name])
            AFC_RFID._spoolman_client = client

        return hooks, prepare

    def _base_routes(self) -> Dict[Tuple[str, str], Any]:
        """
        :return dict: create routes for _BASE_TAG, Spoolman echoing what it stores
        """
        return self._create_routes(
            lambda body: {"id": 99, **body}, patched={"id": 99},
            spool=lambda body: {"id": 500, **body},
            **{"GET /v1/vendor?name=BQ%20Tech": [{"id": 7, "name": "BQ Tech"}]},
            **self._no_filament("BQ Tech PLA"), **self._no_filament("BQ Tech PETG", "PETG"))

    @staticmethod
    def _base_filament(weight: Any) -> Dict[str, Any]:
        """
        :param weight: the filament weight sent
        :return dict: the filament POST body for _BASE_TAG
        """
        return {"name": "BQ Tech PLA", "vendor_id": 7, "material": "PLA", "density": 1.24,
                "diameter": 1.75, "color_hex": "aa0000", "settings_bed_temp": 60,
                "weight": weight}

    @staticmethod
    def _base_logs(weight: str, left: str) -> List[Tuple[str, str]]:
        """
        :param weight: the spool weight as logged
        :param left: the remaining grams in the assignment line
        :return list: the logs of creating and assigning _BASE_TAG's spool
        """
        return [
            ("info", "TEST: created filament #99 in Spoolman:\n"
                     "  vendor: BQ Tech\n"
                     "  material: PLA\n"
                     "  color: #aa0000\n"
                     "  diameter: 1.75mm\n"
                     "  bed temp: 60°C"),
            ("info", f"TEST: created spool #500 in Spoolman:\n"
                     f"  filament weight: {weight}g\n"
                     f"  remaining: {weight}g"),
            ("info", f"TEST: spool #500 ('BQ Tech PLA', #aa0000, {left}g left) assigned to "
                     f"lane1")]

    def test_a_failing_done_callback_is_logged(self):
        def broken() -> None:
            raise RuntimeError("caller gone")

        afc, lane, logger = self._run({"uid": "AA"}, self._routes([]), spoolman=None,
                                      on_done=broken)
        assert logger.messages == [("error", "TEST: finishing the tag read failed: caller gone")]
        assert "in broken" in logger.calls[0][2]["traceback"]

    _MATCHED_LOG = ("info", "TEST: matched spool #300 by tag UID AABB")
    _ASSIGNED_LOG = ("info", "TEST: spool #300 ('Bambu PLA', #00ff00, 100g left) assigned to "
                             "lane1")

    def _asked(self, **options: Any) -> SimpleNamespace:
        """
        Read spool #300's tag and leave Spoolman's answer open until .answer().

        :param options: keywords for _run
        :return SimpleNamespace: afc, lane, logger, reactor and answer
        """
        matched = self._matched(300, "AABB", 100, self._FULL_FILAMENT)
        queue, reactor = self._WriteQueue(), self._Reactor()
        afc, lane, logger = self._run(dict(self._FULL_TAG), self._routes([matched]),
                                      reactor=reactor, queue=queue, **options)

        def answer() -> None:
            """Let the writer thread ask Spoolman, then the reactor take the answer."""
            queue.run()
            reactor.run()

        return SimpleNamespace(afc=afc, lane=lane, logger=logger, reactor=reactor, answer=answer)

    def test_replace_gives_a_lane_the_tags_spool_over_its_own(self):
        read = self._asked(replace=True, lane=self._Lane(spool_id=7))
        read.answer()
        assert read.lane.spool_id == 300
        assert read.logger.messages == [self._MATCHED_LOG, self._ASSIGNED_LOG]

    # Another spool assigned, then the lane emptied or read again.
    @pytest.mark.parametrize("spool_id, resets", [(12, 0), (None, 1)])
    def test_replace_leaves_a_lane_alone_that_changed_while_spoolman_was_asked(self, spool_id,
                                                                               resets):
        spool_out: Dict[str, Any] = {}
        done: List[int] = []
        read = self._asked(replace=True, spool_out=spool_out, on_done=lambda: done.append(1))
        read.lane.spool_id = spool_id
        read.afc.spool._lane_resets["lane1"] = resets
        read.answer()
        assert read.lane.spool_id == spool_id
        assert (read.afc.spool.assigned, spool_out, done) == ([], {}, [1])
        assert read.logger.messages == [
            self._MATCHED_LOG,
            ("info", "TEST: lane1 changed while Spoolman was asked, so spool #300 was not put "
                     "on it")]

    def test_replace_goes_on_when_the_lane_got_the_same_spool_meanwhile(self):
        read = self._asked(replace=True)
        read.lane.spool_id = 300
        read.answer()
        assert read.afc.spool.assigned == [("lane1", 300)]
        assert read.logger.messages == [self._MATCHED_LOG, self._ASSIGNED_LOG]

    def test_without_replace_a_change_of_the_lane_is_not_looked_at(self):
        read = self._asked()
        read.afc.spool._lane_resets["lane1"] = 1
        read.answer()
        assert read.lane.spool_id == 300
        assert read.logger.messages == [self._MATCHED_LOG, self._ASSIGNED_LOG]

    # No spool of the tag, then no answer at all.
    @pytest.mark.parametrize("reachable", [True, False])
    def test_a_scan_that_matches_nothing_clears_the_spool_staged_before(self, reachable):
        spool = self._Spool()
        spool.next_spool_id = 5
        self._run(dict(self._FULL_TAG), self._routes([]) if reachable else {}, set_next=True,
                  spool=spool)
        assert spool.next_spool_id is None

    def test_a_spool_set_for_the_next_load_while_spoolman_was_asked_stays(self):
        spool_out: Dict[str, Any] = {}
        read = self._asked(set_next=True, spool_out=spool_out)
        read.afc.spool.next_spool_id = 12
        read.answer()
        assert (read.afc.spool.next_spool_id, spool_out) == (12, {})
        assert read.logger.messages == [
            self._MATCHED_LOG,
            ("info", "TEST: another spool was scanned or set for the next load while Spoolman "
                     "was asked, so spool #300 was not staged")]

    def test_only_the_newest_scan_stages_its_spool(self):
        read = self._asked(set_next=True)
        # The next tag, which Spoolman does not know, is scanned before the first is answered.
        sync_rfid_to_spoolman(read.afc, read.lane, {**self._FULL_TAG, "uid": "CCDD"}, read.logger,
                              "TEST", set_next=True, reactor=read.reactor, gcmd="callback")
        read.answer()
        assert read.afc.spool.next_spool_id is None
        assert read.logger.messages == [
            self._MATCHED_LOG,
            ("info", "TEST: another spool was scanned or set for the next load while Spoolman "
                     "was asked, so spool #300 was not staged"),
            ("info", "TEST: no Spoolman spool matches UID CCDD and auto-create is OFF "
                     "(set auto_spoolman_create: True in the tag reader's section to create one)")]

    def test_the_tags_spool_is_handed_over_before_on_done(self):
        spool_out: Dict[str, Any] = {}
        seen: List[Dict[str, Any]] = []
        self._run(dict(self._FULL_TAG),
                  self._routes([self._matched(300, "AABB", 100, self._FULL_FILAMENT)]),
                  spool_out=spool_out, on_done=lambda: seen.append(dict(spool_out)))
        assert seen == [self._matched(300, "AABB", 100, self._FULL_FILAMENT)]
        self._run(dict(self._FULL_TAG), self._routes([]), spool_out=spool_out,
                  on_done=lambda: seen.append(dict(spool_out)))
        assert seen[1:] == seen[:1]

    def test_an_error_on_the_moonraker_thread_is_logged_on_the_reactor(self, monkeypatch):
        def broken(*args: Any) -> None:
            raise RuntimeError("db down")

        monkeypatch.setattr(AFC_RFID, "_spoolman_resolve", broken)
        queue, reactor = self._WriteQueue(), self._Reactor()
        done: List[int] = []
        afc, lane, logger = self._run(dict(self._FULL_TAG), self._routes([]), reactor=reactor,
                                      queue=queue, on_done=lambda: done.append(1))
        queue.run()
        assert logger.messages == []
        reactor.run()
        assert logger.messages == [("error", "TEST Spoolman sync failed: db down")]
        assert rfid_traced(logger) == ["TEST Spoolman sync failed: db down"]
        assert lane.spool_id is None
        assert done == [1]


class TestOverlayLaneSpool:
    TAG = {"material": "PETG", "sub_type": "Basic", "color_hex": "00ff00",
           "multi_color": ["00ff00"], "extruder_temp": 240, "bed_temp": 80, "diameter": 2.85}

    def test_the_lanes_spool_wins_over_the_tag(self):
        lane = rfid_lane()
        shows = {"spool_id": 7, "filament_name": "Basic PLA", "spool_vendor": "Bambu Lab",
                 "material": "PLA", "extruder_temp": 220, "bed_temp": 60, "weight": 512.6,
                 "filament_diameter": 1.75, "color": "#ff0000"}
        for name, value in shows.items():
            setattr(lane, name, value)
        tag = dict(self.TAG)
        assert overlay_lane_spool(lane, tag) == {
            "display_name": "Basic PLA", "brand": "Bambu Lab", "material": "PLA",
            "sub_type": "Basic", "color_hex": "00ff00", "multi_color": ["#ff0000"],
            "extruder_temp": 220, "bed_temp": 60, "diameter": 1.75, "remaining_weight": 512.6,
            "spool_id": 7}
        assert tag == self.TAG

    def test_every_color_of_the_spool_is_shown(self):
        lane = rfid_lane()
        lane.color, lane.multi_color = "#ff0000", ["ff0000", "0000ff"]
        assert overlay_lane_spool(lane, {})["multi_color"] == ["ff0000", "0000ff"]

    def test_what_the_lane_does_not_know_stays_the_tags(self):
        lane = rfid_lane()
        lane.material = ""
        lane.filament_diameter = lane.weight = None
        assert (lane.color, lane.extruder_temp, lane.spool_id) == ("", None, None)
        assert overlay_lane_spool(lane, dict(self.TAG)) == self.TAG


class TestReplaceLaneFilament:
    @staticmethod
    def _rig(**shows: Any) -> Tuple[Any, AFCLane, RfidSpoolmanMoonraker]:
        """
        :param shows: lane attributes before the read
        :return tuple: (AFC with its real spool object, the lane, moonraker)
        """
        unit = make_ace2_unit(lanes=["lane1"])
        afc = unit.printer.afc
        use_afc_spool(unit.printer)
        afc.moonraker = RfidSpoolmanMoonraker()
        lane = afc.lanes["lane1"]
        for name, value in shows.items():
            setattr(lane, name, value)
        return afc, lane, afc.moonraker

    def test_nothing_of_the_old_spool_is_left(self):
        afc, lane, moonraker = self._rig(
            spool_id=7, material="PETG", sub_type="Rapid", color="#00ff00",
            multi_color=["00ff00", "0000ff"], extruder_temp=240, bed_temp=80, weight=640.0,
            spool_vendor="Elegoo", filament_name="Rapid PETG")
        replace_lane_filament(afc, lane, {"material": "PLA", "color_hex": "ff0000"})
        assert (lane.spool_id, lane.material, lane.sub_type, lane.color, lane.multi_color,
                lane.extruder_temp, lane.bed_temp, lane.spool_vendor, lane.filament_name) == (
            None, "PLA", "", "#ff0000", [], None, 60.0, "", "")
        # The old spool's weight is not the new one's.
        assert lane.weight == 1000

    def test_afcs_own_count_of_what_is_left_stays(self):
        afc, lane, _ = self._rig(spool_id=None, material="PETG", weight=640.0)
        replace_lane_filament(afc, lane, {"material": "PLA"})
        assert (lane.material, lane.weight) == ("PLA", 640.0)

    @pytest.mark.parametrize("tag, material", [({"material": "PLA"}, "PLA"),
                                               ({"color_hex": "ff0000"}, "ABS")])
    def test_the_default_material_is_for_a_tag_that_names_none(self, tag, material):
        afc, lane, _ = self._rig(material="ABS")
        afc.default_material_type = "ABS"
        replace_lane_filament(afc, lane, tag)
        assert lane.material == material

    def test_the_new_filament_is_sent_on_and_saved(self, monkeypatch):
        afc, lane, moonraker = self._rig(map=["T0"])
        params = Recorder()
        monkeypatch.setattr(afc.spool, "set_snapmaker_filament_params", params)
        afc.save_vars = Hook(lambda: params.calls.append("saved"))
        replace_lane_filament(afc, lane, {"material": "PLA", "color_hex": "ff0000"})
        assert (moonraker.lane_data[-1]["material"], moonraker.lane_data[-1]["color"]) == (
            "PLA", "#ff0000")
        assert params.calls == [((lane,), {}), "saved"]


class TestPutTagOnLane:
    Sync = TestSyncRfidToSpoolman
    SPOOL = {"id": 300, "remaining_weight": 412.5, "extra": {"card_uids": '"AABB"'},
             "filament": {"id": 88, "name": "Basic PLA", "material": "PLA", "density": 1.24,
                          "diameter": 1.75, "color_hex": "ff0000", "settings_extruder_temp": 220,
                          "settings_bed_temp": 60}}
    TAG = {"uid": "AABB", "material": "PLA", "color_hex": "ff0000", "diameter": 1.75}
    MATCHED = ("info", "TEST: matched spool #300 by tag UID AABB")
    ASSIGNED = [("debug", "Weight remaining for SpoolID 300: 412.5"),
                ("info", "TEST: spool #300 ('Basic PLA', #ff0000, 412g left) assigned to lane1")]
    NO_MATCH = ("info", "TEST: no Spoolman spool matches UID AABB and auto-create is OFF "
                        "(set auto_spoolman_create: True in the tag reader's section to create "
                        "one)")
    REPLACED = ("info", "TEST: the tag on lane1 replaced spool #7. SET_SPOOL_ID LANE=lane1 "
                        "SPOOL_ID=7 puts it back.")

    def _rig(self, spools: List[Dict[str, Any]], spool_id: Optional[int] = 7) -> SimpleNamespace:
        """
        lane1 showing green PETG, on the real AFC_spool, with a Spoolman that answers at .answer().

        :param spools: Spoolman's spools
        :param spool_id: the spool the lane has
        :return SimpleNamespace: afc, unit, lane, logger, active (what the toolhead was said to
        use), done (what on_done was called with), put and answer
        """
        unit = make_ace2_unit(lanes=["lane1"])
        printer, afc = unit.printer, unit.printer.afc
        use_afc_spool(printer)
        call_remote_method = Recorder()
        printer.add_object("webhooks", SimpleNamespace(call_remote_method=call_remote_method))
        afc.moonraker = RfidSpoolmanMoonraker(self.Sync()._routes(spools), logger=printer.logger)
        afc.moonraker._write_queue = queue = self.Sync._WriteQueue()
        afc.spoolman = "http://spoolman:7912"
        unit.lane_loaded = Recorder()
        lane = afc.lanes["lane1"]
        lane.spool_id, lane.material, lane.color, lane.weight = spool_id, "PETG", "#00ff00", 640.0
        printer.logger.clear()
        reactor = self.Sync._Reactor()
        rig = SimpleNamespace(afc=afc, unit=unit, lane=lane, logger=printer.logger, done=[],
                              active=call_remote_method.calls, reactor=reactor)

        def put(**options: Any) -> None:
            """:param options: more keywords for put_tag_on_lane"""
            put_tag_on_lane(afc, lane, dict(self.TAG), printer.logger, "TEST", reactor,
                            rig.done.append, gcmd="callback", **options)

        def answer() -> None:
            """Let the writer thread ask Spoolman, then the reactor take the answer."""
            queue.run()
            reactor.run()

        rig.put, rig.answer = put, answer
        return rig

    def test_the_tags_values_go_on_at_once_and_its_spool_with_the_answer(self):
        rig = self._rig([self.SPOOL])
        rig.put()
        assert (rig.lane.spool_id, rig.lane.material, rig.lane.color) == (None, "PLA", "#ff0000")
        assert (rig.done, rig.logger.messages) == ([], [])
        rig.answer()
        assert (rig.lane.spool_id, rig.lane.weight) == (300, 412.5)
        assert rig.done == [True]
        assert rig.logger.messages == [self.MATCHED, *self.ASSIGNED]

    def test_a_lane_that_lost_its_spool_says_how_to_put_it_back(self):
        rig = self._rig([])
        rig.put()
        rig.answer()
        assert (rig.lane.spool_id, rig.lane.material) == (None, "PLA")
        assert rig.done == [False]
        assert rig.logger.messages == [self.NO_MATCH, self.REPLACED]

    def test_a_lane_that_had_no_spool_lost_none(self):
        rig = self._rig([], spool_id=None)
        rig.put()
        rig.answer()
        assert rig.done == [False]
        assert rig.logger.messages == [self.NO_MATCH]

    def test_a_spool_afc_refuses_is_not_on_the_lane(self):
        # AFC takes no spool with nothing left on it, and says so itself.
        rig = self._rig([{**self.SPOOL, "remaining_weight": 0}])
        rig.put()
        rig.answer()
        assert rig.lane.spool_id is None
        assert rig.done == [False]
        assert rig.logger.messages == [
            self.MATCHED, ("debug", "Weight remaining for SpoolID 300: 0"), self.REPLACED]
        assert len(rig.afc.error.AFC_error.calls) == 1

    def test_a_uid_only_tag_waits_for_its_spool(self):
        rig = self._rig([self.SPOOL])
        rig.put(decoded=False)
        assert (rig.lane.spool_id, rig.lane.material, rig.lane.weight) == (7, "PETG", 640.0)
        rig.answer()
        assert (rig.lane.spool_id, rig.lane.material, rig.lane.weight) == (300, "PLA", 412.5)
        assert rig.done == [True]
        assert rig.unit.lane_loaded.calls == []

    def test_a_uid_only_tag_without_a_spool_leaves_the_lane_as_it_is(self):
        rig = self._rig([])
        rig.put(decoded=False)
        rig.answer()
        assert (rig.lane.spool_id, rig.lane.material, rig.lane.weight) == (7, "PETG", 640.0)
        assert rig.done == [False]
        assert rig.logger.messages == [self.NO_MATCH]

    def test_a_spool_set_by_hand_before_the_answer_stays(self):
        rig = self._rig([self.SPOOL])
        rig.put()
        rig.lane.spool_id = 12
        rig.answer()
        assert rig.lane.spool_id == 12
        assert rig.done == [False]
        assert rig.logger.messages == [
            self.MATCHED,
            ("info", "TEST: lane1 changed while Spoolman was asked, so spool #300 was not put "
                     "on it")]

    def test_a_second_read_before_the_answer_voids_the_first(self):
        rig = self._rig([self.SPOOL])
        rig.put()
        rig.put()
        rig.answer()
        assert rig.lane.spool_id == 300
        assert rig.done == [False, True]
        assert rig.logger.messages == [
            self.MATCHED,
            ("info", "TEST: lane1 changed while Spoolman was asked, so spool #300 was not put "
                     "on it"),
            self.REPLACED, self.MATCHED, *self.ASSIGNED]

    def test_a_spool_is_only_created_when_allowed(self):
        rig = self._rig([])
        rig.put(allow_create=True)
        rig.answer()
        assert rig.afc.moonraker.sent("POST", "/v1/filament")[0]["material"] == "PLA"

    @pytest.mark.parametrize("spools, active", [([SPOOL], 300), ([], None)])
    def test_spoolman_is_told_what_the_toolhead_uses_now(self, spools, active):
        rig = self._rig(spools)
        rig.afc.current = "lane1"
        rig.put()
        rig.answer()
        assert rig.active == [(("spoolman_set_active_spool",), {"spool_id": active})]

    def test_a_lane_that_is_not_in_the_toolhead_changes_nothing_there(self):
        rig = self._rig([self.SPOOL])
        rig.afc.current = "lane2"
        rig.put()
        rig.answer()
        assert rig.active == []

    def test_a_loaded_lane_shows_its_new_color(self):
        rig = self._rig([], spool_id=None)
        set_lane_state(rig.lane, load=True)
        rig.put()
        assert rig.unit.lane_loaded.calls == []          # apart from the read
        rig.reactor.run()
        assert rig.unit.lane_loaded.calls == [((rig.lane,), {"force": True, "gcmd": "callback"})]

    @pytest.mark.parametrize("load_state, known", [(False, True), (True, False)])
    def test_an_empty_lane_or_one_without_a_unit_shows_none(self, load_state, known):
        rig = self._rig([], spool_id=None)
        set_lane_state(rig.lane, load=load_state)
        if not known:
            rig.afc.units.clear()
        rig.put()
        rig.reactor.run()
        assert rig.unit.lane_loaded.calls == []


class TestAFCUnitRFIDMap:
    def test_a_read_becomes_a_slot_info(self):
        reader, _ = rfid_reader()
        tag = {"uid": "DEADBEEF", "tag_type": "MifareClassic1k", "filament": {
            "type": "PLA", "manufacturer": "Bambu", "color_argb": 0xFFE7C1D5,
            "colors_argb": [0xFFE7C1D5, 0xFF8EC9E9], "hotend_min_c": 190, "hotend_max_c": 230,
            "bed_temp_c": 60}}
        assert reader._map(tag) == {
            "material": "PLA", "color_hex": "e7c1d5", "multi_color": ["e7c1d5", "8ec9e9"],
            "is_dual_color": True, "sku": "", "brand": "Bambu", "sub_type": "", "diameter": 1.75,
            "extruder_temp": 210, "bed_temp": 60, "mfg_date": "", "uid": "DEADBEEF",
            "weight_g": None, "extruder_temp_min": 190, "extruder_temp_max": 230,
            "tag_type": "MifareClassic1k"}


class TestAFCUnitRFIDHomingAvailable:
    @staticmethod
    def _available(homing: Any = True, **lane: Any) -> bool:
        """
        :param homing: AFC's homing setting, None for an AFC without it
        :param lane: lane attributes, those of a lane that can home by default
        :return bool: the answer
        """
        reader, _ = rfid_reader()
        if homing is not None:
            reader.afc.homing_enabled = homing
        return reader._homing_available(
            SimpleNamespace(**{"move_to": Recorder(), "load_es": "load", **lane}))

    def test_a_lane_that_can_home(self):
        assert self._available() is True

    @pytest.mark.parametrize("without", [{"move_to": None}, {"load_es": None},
                                         {"homing": False}, {"homing": None}])
    def test_each_missing_part_rules_it_out(self, without):
        assert self._available(**without) is False

    def test_a_lane_that_knows_no_homing(self):
        reader, _ = rfid_reader()
        reader.afc.homing_enabled = True
        assert reader._homing_available(SimpleNamespace()) is False


class TestAFCUnitRFIDSeated:
    @pytest.mark.parametrize("lane, seated", [
        ({"raw_load_state": False, "load_state": True}, False),
        ({"raw_load_state": True, "load_state": False}, True),
        ({"raw_load_state": None, "load_state": 1}, True),
        ({"load_state": True}, True), ({"load_state": False}, False), ({}, False)])
    def test_the_raw_reading_wins_over_the_debounced_one(self, lane, seated):
        reader, _ = rfid_reader()
        assert reader._seated(SimpleNamespace(**lane)) is seated


class TestAFCUnitRFIDNextSpoolStays:
    def test_a_spool_set_for_the_load_stays(self):
        reader, lane = rfid_reader()
        reader.afc.spoolman = "http://spoolman:7912"
        assert reader._next_spool_stays(lane, 5) is True
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: lane1 keeps spool #5, which was set for this load")]

    @pytest.mark.parametrize("spool_id, spoolman", [(None, "http://spoolman:7912"), (5, None)])
    def test_no_spool_was_set_or_none_can_be_put_on(self, spool_id, spoolman):
        reader, lane = rfid_reader()
        reader.afc.spoolman = spoolman
        assert reader._next_spool_stays(lane, spool_id) is False
        assert reader.logger.messages == []


class TestAFCUnitRFIDResolveAutoCreate:
    def test_the_lanes_unit_or_the_readers_own_setting_allows_it(self):
        reader, lane = rfid_reader()
        assert (reader.auto_create, reader._resolve_auto_create(lane)) == (False, False)
        lane.unit_obj.auto_spoolman_create = True
        assert reader._resolve_auto_create(lane) is True
        lane.unit_obj.auto_spoolman_create = False
        reader.auto_create = True
        assert reader._resolve_auto_create(lane) is True
        assert reader.logger.messages == []


class TestAFCUnitRFIDRecordTagRead:
    def test_stores_under_string_key_and_returns_record(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        assert not hasattr(reader, "_tag_reads")
        rec = reader.record_tag_read("lane1", {"material": "PLA", "sku": ""})
        assert rec == {"material": "PLA", "decoded": True, "scan_time": 1000.0}
        assert reader._tag_reads == {"lane1": rec}
        assert reader.logger.messages == []

    def test_failed_decode_records_uid(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        rec = reader.record_tag_read(3, None, decoded=False, uid="AABB",
                                     tag_type="MifareClassic1k")
        assert rec == {"uid": "AABB", "tag_type": "MifareClassic1k", "decoded": False,
                       "scan_time": 1000.0}
        assert reader._tag_reads == {"3": rec}
        assert reader.logger.messages == []

    def test_new_read_overwrites_old(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", {"material": "PLA"})
        reader.record_tag_read("lane2", {"material": "ABS"})
        rfid_wall_clock[0] = 1005.0
        reader.record_tag_read("lane1", {"material": "PETG"})
        assert reader._tag_reads == {
            "lane1": {"material": "PETG", "decoded": True, "scan_time": 1005.0},
            "lane2": {"material": "ABS", "decoded": True, "scan_time": 1000.0}}
        assert reader.logger.messages == []


class TestAFCUnitRFIDLastReadsStatus:
    def test_empty_before_first_read(self):
        reader, _ = rfid_reader()
        assert reader.last_reads_status() == {}
        assert not hasattr(reader, "_tag_reads")
        assert reader.logger.messages == []

    def test_returns_copy(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", {"material": "PLA"})
        status = reader.last_reads_status()
        assert status == {"lane1": {"material": "PLA", "decoded": True, "scan_time": 1000.0}}
        status.clear()
        assert reader.last_reads_status() == {
            "lane1": {"material": "PLA", "decoded": True, "scan_time": 1000.0}}
        assert reader.logger.messages == []


class TestAFCUnitRFIDUndecodedHint:
    def test_hint_for_fresh_undecoded_read(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", None, decoded=False, uid="AABB",
                               tag_type="MifareClassic1k")
        assert reader.undecoded_hint("lane1") == (
            " (saw tag UID AABB, MifareClassic1k, no decoder/key matched)")
        assert reader.logger.messages == []

    def test_hint_without_tag_type(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", None, decoded=False, uid="AABB")
        assert reader.undecoded_hint("lane1") == " (saw tag UID AABB, no decoder/key matched)"
        assert reader.logger.messages == []

    def test_no_hint_for_decoded_read(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", {"material": "PLA", "uid": "AABB"})
        assert reader.undecoded_hint("lane1") == ""
        assert reader.logger.messages == []

    def test_no_hint_without_uid(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", None, decoded=False)
        assert reader.undecoded_hint("lane1") == ""
        assert reader.logger.messages == []

    def test_no_hint_when_stale(self, rfid_wall_clock):
        reader, _ = rfid_reader()
        reader.record_tag_read("lane1", None, decoded=False, uid="AABB")
        rfid_wall_clock[0] = 1010.0
        assert reader.undecoded_hint("lane1") == " (saw tag UID AABB, no decoder/key matched)"
        rfid_wall_clock[0] = 1011.0
        assert reader.undecoded_hint("lane1") == ""
        assert reader.undecoded_hint("lane1", max_age=20.0) == (
            " (saw tag UID AABB, no decoder/key matched)")
        assert reader.logger.messages == []

    def test_no_hint_for_unknown_key(self):
        reader, _ = rfid_reader()
        assert reader.undecoded_hint("nope") == ""
        assert reader.logger.messages == []


class TestAFCUnitRFIDApplyToLane:
    # map_tag_to_slot_info's answer for an empty read.
    _DEFAULTS = {"material": "", "color_hex": "", "multi_color": [], "is_dual_color": False,
                 "sku": "", "brand": "", "sub_type": "", "diameter": 1.75,
                 "extruder_temp": None, "bed_temp": None, "mfg_date": "", "uid": "",
                 "weight_g": None}

    TAG = {"uid": "aa", "filament": {"type": "PLA", "color_argb": 0xFFFF0000}}
    #: What the lane shows before the read: the last spool, half used.
    OLD = {"spool_id": 7, "material": "PETG", "color": "#00ff00", "weight": 640.0,
           "bed_temp": 80.0, "filament_name": "Old PETG"}

    def _rig(self, routes: Dict[Tuple[str, str], Any], **shows: Any
             ) -> Tuple[AFC_ACE2_RFID, AFCLane, RfidSpoolmanMoonraker]:
        """
        A reader and its lane with a Spoolman that answers at once.

        :param routes: the moonraker's Spoolman answers
        :param shows: lane attributes before the read
        :return tuple: (reader, lane, moonraker)
        """
        reader, lane = rfid_reader()
        moonraker = RfidSpoolmanMoonraker(routes, logger=reader.logger)
        reader.afc.moonraker = moonraker
        reader.afc.spoolman = "http://spoolman:7912"
        for name, value in shows.items():
            setattr(lane, name, value)
        return reader, lane, moonraker

    def test_the_tags_spool_replaces_the_one_the_lane_had(self, rfid_wall_clock):
        spool = {"id": 300, "remaining_weight": 412.5, "extra": {"card_uids": '"AA"'},
                 "filament": {"id": 88, "name": "Basic PLA", "vendor": {"name": "Bambu Lab"},
                              "material": "PLA", "density": 1.24, "diameter": 1.75,
                              "color_hex": "ff0000", "settings_extruder_temp": 220,
                              "settings_bed_temp": 60}}
        reader, lane, moonraker = self._rig(TestSyncRfidToSpoolman()._routes([spool]), **self.OLD)
        reader.apply_to_lane(lane, dict(self.TAG), gcmd="callback")
        assert (lane.spool_id, lane.material, lane.color, lane.weight, lane.filament_name) == (
            300, "PLA", "#ff0000", 412.5, "Basic PLA")
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: matched spool #300 by tag UID AA"),
            ("debug", "Weight remaining for SpoolID 300: 412.5"),
            ("info", "ACE2 RFID: spool #300 ('Basic PLA', #ff0000, 412g left) assigned to lane1")]
        assert reader.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n"
                     "  Name: Basic PLA\n"
                     "  Brand: Bambu Lab\n"
                     "  Material: PLA\n"
                     "  Color: #ff0000\n"
                     "  Diameter: 1.75mm\n"
                     "  Nozzle temp: 220°C\n"
                     "  Bed temp: 60°C\n"
                     "  Remaining: 412g\n"
                     "  Tag UID: aa\n"
                     "  Spoolman ID: 300")]

    def test_a_tag_without_a_spool_leaves_its_own_values(self, rfid_wall_clock):
        reader, lane, moonraker = self._rig(TestSyncRfidToSpoolman()._routes([]), **self.OLD)
        out = reader.apply_to_lane(lane, dict(self.TAG), gcmd="callback")
        assert out == {**self._DEFAULTS, "material": "PLA", "color_hex": "ff0000",
                       "multi_color": ["ff0000"], "uid": "aa", "bed_temp": 60}
        assert (lane.spool_id, lane.material, lane.color, lane.weight, lane.bed_temp,
                lane.filament_name) == (None, "PLA", "#ff0000", 1000, 60.0, "")
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: no Spoolman spool matches UID AA and auto-create is OFF "
                     "(set auto_spoolman_create: True in the tag reader's section to create one)"),
            ("info", "ACE2 RFID: the tag on lane1 replaced spool #7. SET_SPOOL_ID LANE=lane1 "
                     "SPOOL_ID=7 puts it back.")]
        assert reader.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n"
                     "  Name: PLA\n"
                     "  Material: PLA\n"
                     "  Color: #ff0000\n"
                     "  Diameter: 1.75mm\n"
                     "  Bed temp: 60°C\n"
                     "  Tag UID: aa")]
        assert reader.last_reads_status()["lane1"]["decoded"] is True

    def test_a_read_that_gave_only_the_uid_changes_nothing_by_itself(self, rfid_wall_clock):
        reader, lane, moonraker = self._rig(TestSyncRfidToSpoolman()._routes([]), **self.OLD)
        for tag in ({"uid": "aa"}, {"uid": "aa", "filament": None}):
            assert reader.apply_to_lane(lane, tag, gcmd="callback") == {**self._DEFAULTS,
                                                                        "uid": "aa"}
        assert {name: getattr(lane, name) for name in self.OLD} == self.OLD
        assert reader.last_reads_status() == {
            "lane1": {"is_dual_color": False, "diameter": 1.75, "uid": "aa", "decoded": False,
                      "scan_time": 1000.0}}

    def test_a_lane_that_keeps_its_spool_only_takes_what_it_lacks(self, rfid_wall_clock):
        reader, lane, moonraker = self._rig(TestSyncRfidToSpoolman()._routes([]),
                                            **{**self.OLD, "color": ""})
        reader.apply_to_lane(lane, dict(self.TAG), gcmd="callback", keep=True)
        assert (lane.spool_id, lane.material, lane.color) == (7, "PETG", "#ff0000")
        assert moonraker.calls == []
        assert reader.logger.messages == []
        # The read-out names the tag, not the spool the lane keeps.
        assert reader.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n"
                     "  Name: PLA\n"
                     "  Material: PLA\n"
                     "  Color: #ff0000\n"
                     "  Diameter: 1.75mm\n"
                     "  Tag UID: aa")]
        assert reader.last_reads_status()["lane1"]["decoded"] is True

    @pytest.mark.parametrize("auto_create", [True, False])
    def test_the_read_goes_on_with_its_command_and_settings(self, monkeypatch, auto_create):
        reader, lane = rfid_reader()
        reader.auto_create = auto_create
        put = Recorder()
        monkeypatch.setattr(AFC_RFID, "put_tag_on_lane", put)
        gcmd = MockGCodeCommand()
        for tag, decoded in ((dict(self.TAG), True), ({"uid": "bb"}, False)):
            out = reader.apply_to_lane(lane, tag, gcmd=gcmd)
            args, kwargs = put.calls.pop()
            assert args[:-1] == (reader.afc, lane, out, reader.logger, "ACE2 RFID", reader.reactor)
            assert kwargs == {"decoded": decoded, "allow_create": auto_create, "gcmd": gcmd}


class TestAFCUnitRFIDConsoleReadOut:
    class _BrokenGcode:
        """A gcode object whose console write fails."""

        def respond_info(self, msg: str, log: bool = True) -> None:
            """
            :param msg: console line
            :param log: Klipper's flag
            """
            error_str = "ui down"
            raise RuntimeError(error_str)

    def test_prints_the_tag(self):
        reader, lane = rfid_reader()
        # The lane still has another spool, which is not the one that was read.
        lane.spool_id, lane.filament_name, lane.material = 7, "Old PETG", "PETG"
        reader._console_read_out(lane, {"material": "PLA", "color_hex": "00ff00"})
        assert reader.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n"
                     "  Name: PLA\n"
                     "  Material: PLA\n"
                     "  Color: #00ff00")]
        assert reader.logger.messages == []

    def test_a_matched_tag_is_printed_with_the_lanes_spool(self):
        reader, lane = rfid_reader()
        lane.spool_id, lane.filament_name, lane.spool_vendor = 7, "Basic PLA", "Bambu Lab"
        lane.weight = 512.6
        slot = {"material": "PLA"}
        reader._console_read_out(lane, slot, matched=True)
        assert reader.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n"
                     "  Name: Basic PLA\n"
                     "  Brand: Bambu Lab\n"
                     "  Material: PLA\n"
                     "  Diameter: 1.75mm\n"
                     "  Remaining: 513g\n"
                     "  Spoolman ID: 7")]
        assert slot == {"material": "PLA"}
        assert reader.logger.messages == []

    def test_bare_uid_summary_not_printed(self):
        reader, lane = rfid_reader()
        reader._console_read_out(lane, {"uid": "AABB"})
        assert reader.gcode.messages == []
        assert reader.logger.messages == []

    def test_exception_logged_debug(self):
        reader, lane = rfid_reader()
        reader.gcode = self._BrokenGcode()
        reader._console_read_out(lane, {"material": "PLA"})
        assert reader.logger.messages == [
            ("debug", "ACE2 RFID console read-out skipped: ui down")]
        assert "in respond_info" in reader.logger.calls[0][2]["traceback"]


class TestVersionTuple:
    @pytest.mark.parametrize("version, want", [
        ("0.27.1", (0, 27)), ("v1.2", (1, 2)), ("0.22.1-dev", (0, 22)), ("", None),
        (None, None), ("abc", None)])
    def test_version_tuple(self, version, want):
        assert AFC_RFID._version_tuple(version) == want


class TestSpoolmanUidOk:
    @pytest.mark.parametrize("uid, ok", [
        ("AABB", True), ("ABC", False), ("S0395", False), ("", False), ("A" * 66, False),
        ("A" * 64, True)])
    def test_spoolman_uid_ok(self, uid, ok):
        assert AFC_RFID._spoolman_uid_ok(uid) is ok


class TestSpoolmanTagFormat:
    @pytest.mark.parametrize("slot, want", [
        ({"brand": "Bambu", "tag_type": "MifareClassic1k"}, "bambu"),
        ({"brand": "Bambu Lab"}, "bambu"),
        ({"brand": "Creality", "tag_type": "MifareClassic1k"}, "creality"),
        ({"brand": "QIDI"}, "qidi"),
        ({"brand": "Snapmaker", "tag_type": "MifareClassic1k"}, "mifare_classic"),
        ({"brand": "Elegoo", "tag_type": "MifareUltralight"}, "ntag"),
        ({}, None), (None, None)])
    def test_spoolman_tag_format(self, slot, want):
        assert AFC_RFID.spoolman_tag_format(slot) == want


class TestSpoolmanClientHasNativeTags:
    def test_a_0_27_server_has_native_tags_before_any_spool_exists(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/info"): {"version": "0.27.0"}})
        assert client.has_native_tags() is True
        assert client.has_native_tags() is True
        assert moonraker.calls == [("GET", "/v1/info", None, False)]

    def test_a_spool_record_outranks_the_version(self):
        client, moonraker = rfid_spoolman_client({("GET", "/v1/info"): {"version": "0.27.0"}})
        client._learn_native_tags({"id": 1})
        assert client.has_native_tags() is False
        assert moonraker.calls == []

    def test_an_unanswered_version_is_asked_again_after_a_minute(self, monkeypatch):
        client, moonraker = rfid_spoolman_client()
        clock = [100.0]
        monkeypatch.setattr(time, "monotonic", lambda: clock[0])
        assert client.has_native_tags() is False
        clock[0] += 30.0
        assert client.has_native_tags() is False
        clock[0] += 31.0
        assert client.has_native_tags() is False
        assert moonraker.calls == [("GET", "/v1/info", None, False)] * 2

    def test_a_known_answer_asks_nothing(self):
        client, moonraker = rfid_spoolman_client()
        client.native_tags = True
        assert client.has_native_tags() is True
        assert moonraker.calls == []


class TestSpoolmanClientUnlinkSpoolTag:
    def test_unlink_reads_the_spool_back_past_moonrakers_failed_204(self):
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool/9"): {"id": 9, "tags": [{"uid": "EEFF"}]}})
        assert client.unlink_spool_tag(9, "cc:dd") is True
        assert moonraker.calls == [("DELETE", "/v1/spool/9/tag/CCDD", None, False),
                                   ("GET", "/v1/spool/9", None, False)]
        assert moonraker.logger.messages == []

    def test_unlink_that_did_not_take_is_an_error(self):
        client, moonraker = rfid_spoolman_client(
            {("GET", "/v1/spool/9"): {"id": 9, "tags": [{"uid": "CCDD"}]}})
        assert client.unlink_spool_tag(9, "CCDD") is False
        assert moonraker.logger.messages == [
            ("error", "Spoolman DELETE /v1/spool/9/tag/CCDD failed; spool #9 still holds tag "
                      "CCDD")]

    def test_a_blank_uid_is_false_without_asking(self):
        client, moonraker = rfid_spoolman_client()
        assert client.unlink_spool_tag(9, " : ") is False
        assert moonraker.calls == []
        assert moonraker.logger.messages == []

    def test_a_spool_that_cannot_be_read_back_is_an_error(self):
        client, moonraker = rfid_spoolman_client()
        assert client.unlink_spool_tag(9, "CCDD") is False
        assert moonraker.logger.messages == [(
            "error", "Spoolman DELETE /v1/spool/9/tag/CCDD failed; spool #9 still holds tag "
                     "CCDD")]


class TestSpoolTrayUid:
    def test_reads_the_recorded_roll_id(self):
        spool = {"extra": {"tray_uid": '"00112233445566778899AABBCCDDEEFF"'}}
        assert AFC_RFID._spool_tray_uid(spool) == "00112233445566778899aabbccddeeff"

    def test_no_extra_is_blank(self):
        assert AFC_RFID._spool_tray_uid({"extra": None}) == ""
        assert AFC_RFID._spool_tray_uid({}) == ""


class TestClientNativeTags:
    def test_asks_a_client_that_can_answer(self):
        client, _ = rfid_spoolman_client()
        client.native_tags = True
        assert AFC_RFID._client_native_tags(client) is True
        client.native_tags = False
        assert AFC_RFID._client_native_tags(client) is False

    def test_reads_the_flag_of_a_client_that_cannot_ask(self):
        assert AFC_RFID._client_native_tags(SimpleNamespace(native_tags=1)) is True
        assert AFC_RFID._client_native_tags(SimpleNamespace()) is False


class TestFilamentForTag:
    FILAMENTS = ("GET", "/v1/filament?tag=CCDD")

    def test_the_tagged_filament_and_its_spools(self):
        filament = {"id": 2, "tags": [{"uid": "CCDD"}]}
        spools = [{"id": 4}, {"id": 5}]
        client, moonraker = rfid_spoolman_client({
            self.FILAMENTS: [filament], ("GET", "/v1/spool?filament.id=2"): spools})
        assert AFC_RFID.filament_for_tag(client, "CCDD") == (filament, spools)

    def test_no_tagged_filament(self):
        client, moonraker = rfid_spoolman_client({self.FILAMENTS: []})
        assert AFC_RFID.filament_for_tag(client, "CCDD") == (None, [])
        assert len(moonraker.calls) == 1

    # No filament list, then no list of the found filament's spools.
    @pytest.mark.parametrize("answered", [
        {}, {FILAMENTS: [{"id": 2, "tags": [{"uid": "CCDD"}]}]}])
    def test_an_unanswered_lookup_is_no_miss(self, answered):
        client, moonraker = rfid_spoolman_client(answered)
        with pytest.raises(SpoolmanLookupError):
            AFC_RFID.filament_for_tag(client, "CCDD")
        assert moonraker.logger.messages == []


class TestSpoolMaterial:
    def test_the_filaments_material_lowercased(self):
        assert AFC_RFID._spool_material({"filament": {"material": " PETG "}}) == "petg"

    def test_no_filament_or_material_is_blank(self):
        assert AFC_RFID._spool_material({"filament": None}) == ""
        assert AFC_RFID._spool_material({"filament": {"material": None}}) == ""


class TestMergedUsedWeight:
    def test_the_duplicates_larger_use_wins(self):
        assert AFC_RFID._merged_used_weight({"used_weight": 10}, {"used_weight": "25.456"}) == (
            25.46)

    def test_the_kept_records_larger_or_equal_use_stays(self):
        assert AFC_RFID._merged_used_weight({"used_weight": 25}, {"used_weight": 25}) is None
        assert AFC_RFID._merged_used_weight({"used_weight": 30}, {}) is None

    def test_a_weight_that_is_not_a_number_counts_as_none_used(self):
        assert AFC_RFID._merged_used_weight({"used_weight": "lots"}, {"used_weight": 5}) == 5
        assert AFC_RFID._merged_used_weight({}, {"used_weight": [1]}) is None


class TestBambuTag:
    def test_no_brand_or_a_bambu_brand(self):
        assert AFC_RFID._bambu_tag({}) is True
        assert AFC_RFID._bambu_tag({"brand": "Bambu Lab"}) is True

    def test_another_brand(self):
        assert AFC_RFID._bambu_tag({"brand": "Elegoo"}) is False


class TestBambuVariantId:
    def test_the_variant_id_field(self):
        assert AFC_RFID.bambu_variant_id({"variant_id": " a00-k0 ", "sku": "B01-W1"}) == (
            "A00-K0")

    def test_the_sku_when_the_variant_id_is_not_one(self):
        assert AFC_RFID.bambu_variant_id({"variant_id": "GFA00", "sku": "B01-W1"}) == "B01-W1"

    def test_neither_is_blank(self):
        assert AFC_RFID.bambu_variant_id({"variant_id": "x", "sku": None}) == ""
        assert AFC_RFID.bambu_variant_id(None) == ""

    def test_another_brand_is_blank(self):
        assert AFC_RFID.bambu_variant_id({"brand": "Elegoo", "variant_id": "A00-K0"}) == ""


class TestFirstTagColor:
    def test_the_first_of_several_colors(self):
        assert AFC_RFID._first_tag_color({"multi_color": ["#AA0000", "00BB00"]}) == "aa0000"

    def test_the_single_color_then_the_color_field(self):
        assert AFC_RFID._first_tag_color({"color_hex": "#00FF00", "color": "0000ff"}) == (
            "00ff00")
        assert AFC_RFID._first_tag_color({"color": "0000FF"}) == "0000ff"

    def test_black_when_the_tag_says_so(self):
        assert AFC_RFID._first_tag_color({"color_black": True}) == "000000"

    def test_no_color_is_blank(self):
        assert AFC_RFID._first_tag_color({}) == ""
        assert AFC_RFID._first_tag_color({"multi_color": [None], "color_black": False}) == ""


class TestDeferredLogInit:
    def test_starts_empty(self):
        assert AFC_RFID._DeferredLog().entries == []


class TestDeferredLogInfo:
    def test_records_the_line_and_its_flag(self):
        log = AFC_RFID._DeferredLog()
        log.info("a")
        log.info("b", console_only=True)
        assert log.entries == [("info", "a", {"console_only": False}),
                               ("info", "b", {"console_only": True})]


class TestDeferredLogWarning:
    def test_records_the_line(self):
        log = AFC_RFID._DeferredLog()
        log.warning("careful")
        assert log.entries == [("warning", "careful", {})]


class TestDeferredLogDebug:
    def test_records_the_line_and_its_options(self):
        log = AFC_RFID._DeferredLog()
        log.debug("d", only_debug=True, traceback="tb")
        assert log.entries == [("debug", "d", {"only_debug": True, "traceback": "tb"})]


class TestDeferredLogError:
    def test_records_the_line_and_its_options(self):
        log = AFC_RFID._DeferredLog()
        log.error("e", traceback="tb", stack_name="stack")
        assert log.entries == [("error", "e", {"traceback": "tb", "stack_name": "stack"})]


class TestDeferredLogReplay:
    def test_replays_each_line_with_its_keywords_and_empties(self):
        log = AFC_RFID._DeferredLog()
        log.info("a", console_only=True)
        log.warning("w")
        log.debug("d", only_debug=True, traceback="where")
        log.error("e", traceback="there", stack_name="stack")
        logger = AceLogger()
        log.replay(logger)
        assert logger.calls == [
            ("info", "a", {"console_only": True}), ("warning", "w", {}),
            ("debug", "d", {"only_debug": True, "traceback": "where"}),
            ("error", "e", {"traceback": "there", "stack_name": "stack"})]
        assert log.entries == []


class TestSpoolmanPrepare:
    @staticmethod
    def _afc(spoolman: Any = "http://spoolman", moonraker: Any = "mr") -> Any:
        return SimpleNamespace(spoolman=spoolman, moonraker=moonraker)

    def test_gathers_the_tags_fields(self):
        slot = {"brand": "Elegoo", "material": "PETG", "sub_type": "Rapid",
                "color_hex": "#AA0000", "multi_color": ["#AA0000", "00BB00", ""],
                "diameter": 2.85, "extruder_temp": 240, "bed_temp": 80, "weight_g": "750",
                "sku": " E1 ", "density": 1.3}
        lane = SimpleNamespace(spool_id=None)
        assert AFC_RFID._spoolman_prepare(self._afc(), lane, slot, False) == {
            "brand": "Elegoo", "material": "PETG", "sub_type": "Rapid",
            "color_hex": "#AA0000", "multi_color": ["#AA0000", "00BB00", ""],
            "scanned_colors": ["aa0000", "00bb00"], "is_multi": True, "diameter": 2.85,
            "ext_temp": 240, "bed_temp": 80, "net_weight": 750.0, "sku": "E1",
            "density": 1.3}

    def test_the_defaults_for_a_bare_tag(self):
        slot: Dict[str, Any] = {"material": "PLA", "weight_g": "heavy"}
        prep = AFC_RFID._spoolman_prepare(self._afc(), SimpleNamespace(), slot, False)
        assert prep == {
            "brand": "", "material": "PLA", "sub_type": "", "color_hex": None,
            "multi_color": [], "scanned_colors": [], "is_multi": False, "diameter": 1.75,
            "ext_temp": None, "bed_temp": 60, "net_weight": 1000, "sku": "", "density": 1.24}
        # The material's bed temperature is written back to the tag's fields.
        assert slot["bed_temp"] == 60

    def test_one_color_and_an_unknown_material(self):
        slot: Dict[str, Any] = {"material": "", "color_hex": "#AA0000", "weight_g": 0}
        prep = AFC_RFID._spoolman_prepare(self._afc(), SimpleNamespace(), slot, False)
        assert (prep["multi_color"], prep["is_multi"]) == (["#AA0000"], False)
        assert (prep["bed_temp"], prep["net_weight"]) == (None, 1000)
        assert "bed_temp" not in slot

    def test_no_spoolman_or_moonraker_is_none(self):
        lane = SimpleNamespace(spool_id=None)
        assert AFC_RFID._spoolman_prepare(self._afc(spoolman=None), lane, {}, False) is None
        assert AFC_RFID._spoolman_prepare(self._afc(moonraker=None), lane, {}, False) is None

    def test_a_lane_with_a_spool_is_left_alone_unless_staging(self):
        lane = SimpleNamespace(spool_id=7)
        assert AFC_RFID._spoolman_prepare(self._afc(), lane, {}, False) is None
        assert AFC_RFID._spoolman_prepare(self._afc(), lane, {}, True)["net_weight"] == 1000
        for empty in (None, "", 0):
            lane.spool_id = empty
            assert AFC_RFID._spoolman_prepare(self._afc(), lane, {}, False) is not None

    def test_a_lane_whose_spool_is_replaced_goes_on(self):
        prep = AFC_RFID._spoolman_prepare(self._afc(), SimpleNamespace(spool_id=7), {}, False,
                                          replace=True)
        assert prep["net_weight"] == 1000


class TestSpoolmanApply:
    Lane = TestSyncRfidToSpoolman._Lane
    Spool = TestSyncRfidToSpoolman._Spool

    def _run(self, spool: Any, resolved: Any,
             set_next: bool = False) -> Tuple[Any, AceLogger, List[int]]:
        lane = self.Lane()
        logger = AceLogger()
        finished: List[int] = []
        AFC_RFID._spoolman_apply(SimpleNamespace(spool=spool), lane, logger, "TEST", resolved,
                                 set_next, lambda: finished.append(1), "cmd")
        return lane, logger, finished

    RESOLVED = {"spool_id": 4, "desc": "'Basic PLA'"}

    def test_assigns_the_spool_and_pushes_lane_data(self):
        spool = self.Spool()
        lane, logger, finished = self._run(spool, self.RESOLVED)
        assert spool.assigned == [("lane1", 4)]
        assert lane.sends == 1
        assert logger.messages == [("info", "TEST: spool #4 ('Basic PLA') assigned to lane1")]
        assert finished == [1]

    def test_a_spool_afc_refused_is_not_called_assigned(self):
        spool = self.Spool(refuses=True)
        lane, logger, finished = self._run(spool, self.RESOLVED)
        assert spool.assigned == [("lane1", 4)]
        assert lane.sends == 1
        assert logger.messages == []
        assert finished == [1]

    def test_staging_sets_the_next_spool(self):
        spool = self.Spool()
        lane, logger, finished = self._run(spool, self.RESOLVED, set_next=True)
        assert spool.next_spool_id == 4
        assert spool.assigned == []
        assert lane.sends == 0
        assert logger.messages == [("info", "TEST: spool #4 ('Basic PLA') staged as "
                                            "next_spool_id")]
        assert finished == [1]

    def test_nothing_resolved_only_finishes(self):
        spool = self.Spool()
        lane, logger, finished = self._run(spool, None)
        assert (spool.assigned, lane.sends, logger.messages, finished) == ([], 0, [], [1])


class TestSpoolmanResolve:
    Sync = TestSyncRfidToSpoolman

    #: What Spoolman holds for _FULL_TAG, which the read hands back.
    MATCHED = TestSyncRfidToSpoolman._matched(300, "AABB", 100,
                                              TestSyncRfidToSpoolman._FULL_FILAMENT)

    def _resolve(self, slot: Dict[str, Any], routes: Dict[Tuple[str, str], Any],
                 allow_create: bool = False) -> Tuple[Any, AceLogger, Any]:
        logger = AceLogger()
        afc = self.Sync._AFC(RfidSpoolmanMoonraker(routes, logger=logger), self.Sync._Spool(),
                             "http://spoolman:7912")
        prep = AFC_RFID._spoolman_prepare(afc, self.Sync._Lane(), slot, False)
        result = AFC_RFID._spoolman_resolve(afc, prep, slot, logger, "TEST", allow_create)
        return result, logger, afc

    def test_a_matched_spool_resolves_to_it(self):
        result, logger, _ = self._resolve(dict(self.Sync._FULL_TAG),
                                          self.Sync._routes(self.Sync, [self.MATCHED]))
        assert result == {"spool_id": 300, "desc": "'Bambu PLA', #00ff00, 100g left",
                          "spool": self.MATCHED}
        assert logger.messages == [("info", "TEST: matched spool #300 by tag UID AABB")]

    def test_an_unreachable_spoolman_resolves_nothing(self):
        result, logger, _ = self._resolve(dict(self.Sync._FULL_TAG), {})
        assert result is None
        assert logger.messages == [
            ("info", "TEST: Spoolman unreachable, using the tag's own values on the lane "
                     "(no Spoolman match this scan)")]

    @pytest.mark.parametrize("path, what", [
        ("/v1/spool", "spool list"), ("/v1/vendor?name=Bambu", "vendor list"),
        ("/v1/filament?vendor.id=7&name=Bambu%20PLA&material=PLA", "filament list")])
    def test_an_unanswered_lookup_creates_nothing(self, path, what):
        routes = self.Sync()._create_routes(
            {"id": 99}, patched={"id": 99},
            **{"GET /v1/vendor?name=Bambu": [{"id": 7, "name": "Bambu"}]},
            **self.Sync._no_filament("Bambu PLA"))
        slot = {**self.Sync._CREATE_TAG, "brand": "Bambu"}
        result, logger, afc = self._resolve(dict(slot), dict(routes), allow_create=True)
        assert result["spool_id"] == 500                 # with every answer it is created
        routes[("GET", path)] = None
        result, logger, afc = self._resolve(dict(slot), routes, allow_create=True)
        assert result is None
        assert [call for call in afc.moonraker.calls if call[0] != "GET"] == []
        assert logger.messages == [
            ("warning", f"TEST: Spoolman did not send its {what}, so the tag was not matched "
                        f"and no spool was created. Read the tag again once Spoolman answers.")]

    def test_a_failing_lookup_is_logged_and_resolves_nothing(self, monkeypatch):
        def broken(*args: Any) -> None:
            raise RuntimeError("db down")

        monkeypatch.setattr(AFC_RFID, "match_spool_for_tag", broken)
        result, logger, _ = self._resolve(dict(self.Sync._FULL_TAG),
                                          self.Sync._routes(self.Sync, []))
        assert result is None
        assert logger.messages == [("error", "TEST Spoolman sync failed: db down")]
        assert rfid_traced(logger) == ["TEST Spoolman sync failed: db down"]

    def test_a_tray_match_skips_every_stamp(self, monkeypatch):
        seen: List[Tuple[str, str]] = []

        def by_tray(client: Any, uid: str, tray: str) -> Tuple[Any, bool, Any]:
            seen.append((uid, tray))
            return dict(self.MATCHED), True, None

        monkeypatch.setattr(AFC_RFID, "match_spool_for_tag", by_tray)
        slot = {"material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "extruder_temp": 220, "bed_temp": 60, "sku": "S1", "tray_uid": "CF 34"}
        result, logger, afc = self._resolve(slot, self.Sync._routes(self.Sync, [self.MATCHED]))
        assert result == {"spool_id": 300, "desc": "'Bambu PLA', #00ff00, 100g left",
                          "spool": self.MATCHED}
        assert seen == [("", "cf34")]
        assert logger.messages == [("info", "TEST: matched spool #300 by tray UID cf34")]
        assert afc.moonraker.sent("PATCH", "/v1/spool/300") == []

    def test_a_uid_match_already_on_this_roll_is_left_alone(self, monkeypatch):
        matched = self.Sync._matched(300, "AABB", 100, self.Sync._FULL_FILAMENT)
        matched["extra"]["tray_uid"] = json.dumps("cf34")

        def by_uid(client: Any, uid: str, tray: str) -> Tuple[Any, bool, Any]:
            return copy.deepcopy(matched), False, None

        monkeypatch.setattr(AFC_RFID, "match_spool_for_tag", by_uid)
        slot = {"material": "PLA", "color_hex": "00ff00", "diameter": 1.75,
                "extruder_temp": 220, "bed_temp": 60, "sku": "S1", "tray_uid": "CF34"}
        result, logger, afc = self._resolve(slot, self.Sync._routes(self.Sync, [matched]))
        assert result == {"spool_id": 300, "desc": "'Bambu PLA', #00ff00, 100g left",
                          "spool": matched}
        assert logger.messages == [("info", "TEST: matched spool #300 by tag UID ")]
        assert afc.moonraker.sent("PATCH", "/v1/spool/300") == []

    def test_a_bare_tag_on_an_unnamed_filament_calls_it_unknown(self):
        fil = {"id": 88, "tags": [{"uid": "AABBCCDD"}]}
        routes = self.Sync._routes(
            self.Sync, [], **{"GET /v1/info": {"version": "0.27.1"},
                              "GET /v1/filament?tag=AABBCCDD": [fil],
                              "GET /v1/spool?tag=AABBCCDD": [],
                              "GET /v1/spool?filament.id=88": [],
                              "POST /v1/spool": {"id": 500},
                              "GET /v1/spool/500": {"id": 500, "extra": {}, "tags": []},
                              "GET /v1/spool?tag=AABBCCDD&allow_archived=true": [],
                              "PATCH /v1/spool/500": {"id": 500}})
        result, logger, afc = self._resolve({"uid": "AABBCCDD"}, routes, allow_create=True)
        assert result == {"spool_id": 500, "desc": "''",
                          "spool": {"id": 500, "filament": fil}}
        assert afc.moonraker.sent("POST", "/v1/spool")[0]["filament_id"] == 88
        assert logger.messages == [
            ("info", "TEST: tag UID AABBCCDD identifies filament #88 (Unknown); new spool of "
                     "it in Spoolman"),
            ("info", "TEST: created spool #500 in Spoolman:\n  filament weight: 1000g\n"
                     "  remaining: 1000g"),
            ("debug", "Spoolman: tag AABBCCDD identifies filament #88, so it is not linked "
                      "to spool #500")]

    def test_a_failed_merge_keeps_the_matched_spool(self, monkeypatch):
        merges: List[Tuple[Any, Any]] = []

        def with_dupe(client: Any, uid: str, tray: str) -> Tuple[Any, bool, Any]:
            return dict(self.MATCHED), False, 301

        def failed_merge(client: Any, keep: dict, dupe_id: Any, tray: str, logger: Any,
                         prefix: str) -> None:
            merges.append((keep["id"], dupe_id))

        monkeypatch.setattr(AFC_RFID, "match_spool_for_tag", with_dupe)
        monkeypatch.setattr(AFC_RFID, "merge_duplicate_spool", failed_merge)
        result, logger, _ = self._resolve(dict(self.Sync._FULL_TAG),
                                          self.Sync._routes(self.Sync, [self.MATCHED]))
        assert merges == [(300, 301)]
        assert result == {"spool_id": 300, "desc": "'Bambu PLA', #00ff00, 100g left",
                          "spool": self.MATCHED}
        assert logger.messages == [("info", "TEST: matched spool #300 by tag UID AABB")]


class TestResolveRfidKeys:
    OWN, BAMBU, CREALITY, ENCRYPTION = (bytes([n]) * 16 for n in (0x11, 0xAA, 0xBB, 0xCC))

    def _printer(self, shared: bool = True) -> AcePrinter:
        """
        :param shared: whether it has [AFC_rfid_keys], with every key set
        :return AcePrinter: the printer
        """
        printer = AcePrinter()
        if shared:
            values = {"bambu_master_key": self.BAMBU.hex(), "creality_key": self.CREALITY.hex(),
                      "creality_encryption_key": self.ENCRYPTION.hex()}
            keys = AFC_rfid_keys(AceConfig("AFC_rfid_keys", printer, values))
            printer.add_section("AFC_rfid_keys", keys, values)
        return printer

    def test_without_the_shared_section_the_readers_own_are_all_there_is(self):
        assert resolve_rfid_keys(self._printer(shared=False), self.OWN) == (self.OWN, None, None)

    def test_a_key_the_reader_did_not_set_is_the_shared_one(self):
        assert resolve_rfid_keys(self._printer()) == (self.BAMBU, self.CREALITY, self.ENCRYPTION)

    @pytest.mark.parametrize("which", [0, 1, 2])
    def test_a_key_the_reader_set_wins(self, which):
        own = [None, None, None]
        own[which] = self.OWN
        want = [self.BAMBU, self.CREALITY, self.ENCRYPTION]
        want[which] = self.OWN
        assert resolve_rfid_keys(self._printer(), *own) == tuple(want)
