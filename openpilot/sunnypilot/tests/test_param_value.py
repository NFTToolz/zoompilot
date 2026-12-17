"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import pytest

from openpilot.sunnypilot import param_value
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import OffsetType, Policy


class TestParamValue:
  """Params.put picks its cast by the value's exact type, so an enum member has to go in as the
  plain value behind it. A settings control that stored Policy members crashed the UI on tap."""

  @pytest.mark.parametrize("member", [*Policy, *OffsetType])
  def test_enum_member_becomes_its_plain_int(self, member):
    stored = param_value(member)

    assert type(stored) is int
    assert stored == member.value

  @pytest.mark.parametrize("value", [0, 3, -1, 2.5, "nav", True, False, b"\x01", [1, 2], {"a": 1}])
  def test_plain_values_pass_through_untouched(self, value):
    stored = param_value(value)

    assert stored is value
