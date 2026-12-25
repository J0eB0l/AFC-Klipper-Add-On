"""
Stand-ins the RFID reader tests share: a Moonraker with a Spoolman behind it, and the real
AFC_spool on the ACE tests' printer.
"""

from __future__ import annotations

import copy
import json
from typing import Any, Callable, Dict, List, Optional, Tuple
from urllib.request import Request

from extras.AFC_spool import AFCSpool
from tests.ace_helpers import AceConfig, AceLogger, AcePrinter, Recorder


ProxyCall = Tuple[str, str, Any, bool]


class RfidSpoolmanMoonraker:
    """
    AFC_moonraker stand-in for SpoolmanClient. _get_results is the HTTP edge.

    A moonraker Spoolman proxy request is decoded and answered from
    routes[(method, path)]: an exception instance is raised, a callable is
    called with the request body, anything else is returned as a deep copy.
    An unknown route answers None, as a failed request does. Each proxy
    request lands in .calls as (method, path, body, print_error) and in
    .requests as (url, content type, decoded payload); any other fetch lands
    in .fetches as (url, print_error) and answers fetch_result. What lanes
    show the slicer lands in .lane_data.
    """

    def __init__(self, routes: Optional[Dict[Tuple[str, str], Any]] = None, *,
                 logger: Optional[AceLogger] = None, fetch_result: Any = None) -> None:
        """
        :param routes: answers keyed by (method, path)
        :param logger: AFC logger, a new AceLogger when None
        :param fetch_result: answer to a fetch that is not a proxy request
        """
        self.host = "http://moonraker:7125/"
        self.logger = logger if logger is not None else AceLogger()
        self.routes: Dict[Tuple[str, str], Any] = dict(routes or {})
        self.fetch_result = fetch_result
        self.calls: List[ProxyCall] = []
        self.requests: List[Tuple[str, Optional[str], Dict[str, Any]]] = []
        self.fetches: List[Tuple[Any, bool]] = []
        self.lane_data: List[Dict[str, Any]] = []
        self._write_queue: Any = None

    def _get_results(self, url_string: Any, print_error: bool = True) -> Any:
        """
        :param url_string: URL string or urllib Request
        :param print_error: moonraker's flag, recorded
        :return Any: the routed answer
        """
        if not isinstance(url_string, Request):
            self.fetches.append((url_string, print_error))
            return self.fetch_result
        payload = json.loads(url_string.data.decode("utf-8"))
        self.requests.append((url_string.full_url, url_string.get_header("Content-type"),
                              payload))
        method, path = payload["request_method"], payload["path"]
        body = payload.get("body")
        self.calls.append((method, path, body, print_error))
        answer = self.routes.get((method, path))
        if isinstance(answer, BaseException):
            raise answer
        if callable(answer):
            return answer(body)
        return copy.deepcopy(answer)

    def sent(self, method: str, path: str) -> List[Any]:
        """
        :param method: HTTP method
        :param path: Spoolman path
        :return list: the body of every request made to that route, in order
        """
        return [body for m, p, body, _ in self.calls if (m, p) == (method, path)]

    def get_spool(self, id: int, callback: Callable[[Optional[Dict[str, Any]]], None]) -> None:
        """
        Look a spool up as AFC's client does, answering at once.

        :param id: Spoolman spool id
        :param callback: called with the spool, None when no route has it
        """
        callback(copy.deepcopy(self.routes.get(("GET", f"/v1/spool/{id}"))))

    def send_lane_data(self, data: Dict[str, Any]) -> None:
        """
        :param data: a lane's record for the slicer
        """
        self.lane_data.append(data["value"])


def use_afc_spool(printer: AcePrinter) -> AFCSpool:
    """
    Give the printer's AFC the real AFC_spool, connected as AFC connects it.

    :param printer: the ACE tests' printer
    :return AFCSpool: the spool object, now afc.spool
    """
    afc = printer.afc
    afc.snapmaker_printer = False
    afc.enable_multiple_mapping = False
    afc.disable_weight_check = False
    afc.u1_outside_map_enable = False
    afc.ignore_spoolman_material_temps = False
    afc.function.register_commands = Recorder()
    spool = AFCSpool(AceConfig("AFC_spool", printer))
    spool.register_commands(afc)
    spool.handle_connect()
    afc.spool = spool
    return spool
