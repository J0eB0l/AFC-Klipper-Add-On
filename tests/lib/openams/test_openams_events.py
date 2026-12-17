"""
Unit tests for afc_lib/openams/events.py

One test class per AMSEventBus method: __init__, get_instance, subscribe,
publish.
"""

from __future__ import annotations

from unittest.mock import MagicMock, patch

import pytest

from afc_lib.openams.events import AMSEventBus
from tests.conftest import MockLogger


@pytest.fixture(autouse=True)
def _isolated_singleton():
    """The bus is a process-wide singleton; give each test a fresh one and put
    the original back afterward so other test modules keep theirs."""
    saved = AMSEventBus._instance
    AMSEventBus._instance = None
    yield
    AMSEventBus._instance = saved


class TestAMSEventBusInit:
    def test_starts_empty(self):
        bus = AMSEventBus()
        assert bus._subscribers == {}
        assert bus._event_history == []
        assert bus.logger is None


class TestAMSEventBusGetInstance:
    def test_creates_the_singleton_on_first_call(self):
        bus = AMSEventBus.get_instance()
        assert isinstance(bus, AMSEventBus)
        assert AMSEventBus._instance is bus

    def test_returns_the_same_instance_afterward(self):
        bus1 = AMSEventBus.get_instance()
        bus2 = AMSEventBus.get_instance()
        assert bus1 is bus2

    def test_no_logger_leaves_logger_unset(self):
        bus = AMSEventBus.get_instance()
        assert bus.logger is None

    def test_logger_is_attached_when_none_is_set(self):
        logger = MockLogger()
        bus = AMSEventBus.get_instance(logger=logger)
        assert bus.logger is logger

    def test_logger_attached_to_an_existing_instance_without_one(self):
        bus = AMSEventBus.get_instance()
        logger = MockLogger()
        assert AMSEventBus.get_instance(logger=logger) is bus
        assert bus.logger is logger

    def test_attached_logger_is_not_replaced(self):
        logger1 = MockLogger()
        logger2 = MockLogger()
        bus = AMSEventBus.get_instance(logger=logger1)
        AMSEventBus.get_instance(logger=logger2)
        assert bus.logger is logger1


class TestAMSEventBusSubscribe:
    def test_first_subscriber_creates_the_event_list(self):
        bus = AMSEventBus()
        cb = MagicMock()
        bus.subscribe("evt", cb)
        assert bus._subscribers == {"evt": [(cb, 0)]}

    def test_higher_priority_is_inserted_before_lower(self):
        bus = AMSEventBus()
        low = MagicMock()
        high = MagicMock()
        bus.subscribe("evt", low, priority=0)
        bus.subscribe("evt", high, priority=10)
        assert bus._subscribers["evt"] == [(high, 10), (low, 0)]

    def test_lower_priority_is_appended_after_higher(self):
        bus = AMSEventBus()
        high = MagicMock()
        low = MagicMock()
        bus.subscribe("evt", high, priority=10)
        bus.subscribe("evt", low, priority=0)
        assert bus._subscribers["evt"] == [(high, 10), (low, 0)]

    def test_equal_priority_keeps_subscription_order(self):
        bus = AMSEventBus()
        first = MagicMock()
        second = MagicMock()
        bus.subscribe("evt", first, priority=5)
        bus.subscribe("evt", second, priority=5)
        assert bus._subscribers["evt"] == [(first, 5), (second, 5)]

    def test_inserted_between_higher_and_lower(self):
        bus = AMSEventBus()
        high = MagicMock()
        low = MagicMock()
        mid = MagicMock()
        bus.subscribe("evt", high, priority=10)
        bus.subscribe("evt", low, priority=0)
        bus.subscribe("evt", mid, priority=5)
        assert bus._subscribers["evt"] == [(high, 10), (mid, 5), (low, 0)]

    def test_event_types_are_kept_apart(self):
        bus = AMSEventBus()
        a = MagicMock()
        b = MagicMock()
        bus.subscribe("a", a)
        bus.subscribe("b", b)
        assert bus._subscribers == {"a": [(a, 0)], "b": [(b, 0)]}


class TestAMSEventBusPublish:
    def test_no_subscribers_returns_zero_and_records_history(self):
        bus = AMSEventBus()
        count = bus.publish("some_event", value=1, eventtime=5.0)
        assert count == 0
        assert bus._event_history == [("some_event", 5.0, {"value": 1, "eventtime": 5.0})]

    def test_calls_subscriber_with_event_type_and_kwargs(self):
        bus = AMSEventBus()
        received = {}

        def handler(event_type, **kwargs):
            received["event_type"] = event_type
            received["kwargs"] = kwargs

        bus.subscribe("f1s_changed", handler)
        count = bus.publish("f1s_changed", bay=2, value=True)

        assert count == 1
        assert received["event_type"] == "f1s_changed"
        assert received["kwargs"] == {"bay": 2, "value": True}

    def test_higher_priority_runs_first(self):
        bus = AMSEventBus()
        order = []
        bus.subscribe("evt", lambda event_type, **kw: order.append("low"), priority=0)
        bus.subscribe("evt", lambda event_type, **kw: order.append("high"), priority=10)
        bus.publish("evt")
        assert order == ["high", "low"]

    def test_swallows_subscriber_exceptions(self):
        bus = AMSEventBus()

        def bad_handler(event_type, **kwargs):
            raise RuntimeError("boom")

        good = MagicMock()
        bus.subscribe("evt", bad_handler)
        bus.subscribe("evt", good)

        count = bus.publish("evt")

        assert count == 1  # only the good handler counted
        good.assert_called_once_with(event_type="evt")

    def test_eventtime_defaults_to_wall_clock(self):
        bus = AMSEventBus()
        with patch("afc_lib.openams.events.time.time", return_value=1234.5):
            bus.publish("evt", foo="bar")
        assert bus._event_history == [("evt", 1234.5, {"foo": "bar"})]

    def test_given_eventtime_is_recorded(self):
        bus = AMSEventBus()
        bus.publish("evt", eventtime=7.0)
        assert bus._event_history == [("evt", 7.0, {"eventtime": 7.0})]

    def test_history_at_max_is_not_pruned(self):
        bus = AMSEventBus()
        bus._MAX_HISTORY = 2
        bus._event_history = [("old", -1e9, {})]
        bus.publish("evt", eventtime=1.0)
        # Length 2 is not over the max: the TTL-expired entry is kept.
        assert bus._event_history == [("old", -1e9, {}), ("evt", 1.0, {"eventtime": 1.0})]

    def test_ttl_pruning_can_drop_below_max_without_hard_trim(self):
        bus = AMSEventBus()
        bus._MAX_HISTORY = 2
        # Pre-seed with old (TTL-expired) entries already at the max.
        bus._event_history = [("old1", -1e9, {}), ("old2", -1e9, {})]
        with patch("afc_lib.openams.events.time.monotonic", return_value=5000.0):
            bus.publish("evt", eventtime=4000.0)
        # Cutoff is 5000 - 3600 = 1400: both old entries go, the new one stays.
        assert bus._event_history == [("evt", 4000.0, {"eventtime": 4000.0})]

    def test_history_hard_trimmed_to_newest_when_nothing_expired(self):
        bus = AMSEventBus()
        bus._MAX_HISTORY = 2
        with patch("afc_lib.openams.events.time.monotonic", return_value=5000.0):
            for i in range(4):
                bus.publish("evt", eventtime=4000.0 + i)
        assert bus._event_history == [
            ("evt", 4002.0, {"eventtime": 4002.0}),
            ("evt", 4003.0, {"eventtime": 4003.0}),
        ]
