"""
Unit tests for afc_lib/openams/protocol.py

One test class per function: _oams_enum_name.
"""

from __future__ import annotations

from afc_lib.openams.protocol import OAMSOpCode, OAMSStatus, _oams_enum_name


class TestOamsEnumName:
    def test_known_value(self):
        assert _oams_enum_name(OAMSStatus, 5, "action") == "stopped"

    def test_known_value_with_underscore(self):
        assert _oams_enum_name(OAMSOpCode, 4, "code") == "no spool in bay"

    def test_enum_member_matches_its_int_value(self):
        assert _oams_enum_name(OAMSStatus, OAMSStatus.FORWARD_FOLLOWING, "action") == (
            "forward following")

    def test_unknown_value_falls_back(self):
        assert _oams_enum_name(OAMSStatus, 999, "action") == "action 999"

    def test_non_int_class_attributes_are_skipped(self):
        class Codes:
            NAME = "not an int"
            READY = 1

        assert _oams_enum_name(Codes, 1, "code") == "ready"
        assert _oams_enum_name(Codes, "not an int", "code") == "code not an int"
