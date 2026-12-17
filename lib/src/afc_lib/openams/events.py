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
Process-wide publish/subscribe bus for OpenAMS events.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from afc_lib.utils import AFC_logger


class AMSEventBus:
    """
    Process-wide singleton publish/subscribe bus for OpenAMS events.

    Subscribers are stored per event type ordered by descending priority and
    invoked synchronously on `publish`. A bounded, TTL-pruned history of
    recent events is retained for diagnostics.
    """
    _instance = None
    _lock = threading.RLock()
    _MAX_HISTORY = 500
    _HISTORY_TTL = 3600.0

    def __init__(self) -> None:
        """
        Initialize an empty subscriber map, event history, and logger slot.
        """
        self._subscribers: Dict[str, list[Tuple[Callable, int]]] = {}
        self._event_history: list[Tuple[str, float, dict]] = []
        self.logger: Optional[AFC_logger] = None

    @classmethod
    def get_instance(cls, logger: Optional[AFC_logger] = None) -> AMSEventBus:
        """
        Return the shared event bus singleton, creating it on first call.

        :param logger: optional logger attached if the singleton has none yet.
        :return AMSEventBus: the process-wide event bus instance.
        """
        with cls._lock:
            if cls._instance is None:
                cls._instance = cls()
            if (logger is not None
                and cls._instance.logger is None):
                cls._instance.logger = logger
            return cls._instance

    def subscribe(self, event_type: str, callback: Callable, *, priority: int = 0) -> None:
        """
        Register a callback for an event type, ordered by priority.

        :param event_type: event name to listen for.
        :param callback: callable invoked as `callback(event_type=..., **kwargs)`.
        :param priority: higher priority callbacks run earlier (default 0).
        """
        with self._lock:
            if event_type not in self._subscribers:
                self._subscribers[event_type] = []
            subscribers = self._subscribers[event_type]
            insert_idx = 0
            for i, (existing_callback, existing_priority) in enumerate(subscribers):
                if priority > existing_priority:
                    insert_idx = i
                    break
                insert_idx = i + 1
            subscribers.insert(insert_idx, (callback, priority))

    def publish(self, event_type: str, **kwargs: Any) -> int:
        """
        Record an event in history and dispatch it to all subscribers.
        Exceptions raised by individual subscribers are swallowed so one bad
        callback cannot block the others.

        :param event_type: event name to publish.
        :param kwargs: event payload; `eventtime` defaults to `time.time()`.
        :return int: number of subscribers that handled the event successfully.
        """
        eventtime = kwargs.get('eventtime', time.time())
        with self._lock:
            self._event_history.append((event_type, eventtime, dict(kwargs)))
            if len(self._event_history) > self._MAX_HISTORY:
                cutoff = time.monotonic() - self._HISTORY_TTL
                self._event_history = [e for e in self._event_history if e[1] > cutoff]
                if len(self._event_history) > self._MAX_HISTORY:
                    self._event_history = self._event_history[-self._MAX_HISTORY:]
            subscribers = list(self._subscribers.get(event_type, []))
        if not subscribers:
            return 0
        success_count = 0
        for callback, priority in subscribers:
            try:
                callback(event_type=event_type, **kwargs)
                success_count += 1
            except Exception:
                pass
        return success_count
