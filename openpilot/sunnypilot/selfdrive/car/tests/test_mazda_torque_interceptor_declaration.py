"""The driver's MoreTorque Torque Interceptor declaration, stored in a file of its own because the
prebuilt release cannot take a new Params key without rebuilding libparams_c.so."""
from pathlib import Path

import pytest

from openpilot.sunnypilot.selfdrive.car import mazda_torque_interceptor as ti


@pytest.fixture
def path(tmp_path: Path) -> Path:
  return tmp_path / "zoompilot_local" / ti.DECLARATION_NAME


def test_missing_file_is_not_declared(path: Path):
  assert not path.exists()
  assert ti.is_declared(path) is False


@pytest.mark.parametrize("on", [True, False])
def test_declare_round_trip(path: Path, on: bool):
  ti.declare(on, path)
  assert ti.is_declared(path) is on
  assert path.read_text() == ("1" if on else "0")


def test_declare_off_after_on(path: Path):
  ti.declare(True, path)
  ti.declare(False, path)
  assert ti.is_declared(path) is False


@pytest.mark.parametrize("content", ["", "0", "2", "yes", "true", "1 1", "\x00"])
def test_only_a_one_declares(path: Path, content: str):
  path.parent.mkdir(parents=True)
  path.write_text(content)
  assert ti.is_declared(path) is False


@pytest.mark.parametrize("content", ["1", "1\n", " 1 "])
def test_one_with_whitespace_declares(path: Path, content: str):
  path.parent.mkdir(parents=True)
  path.write_text(content)
  assert ti.is_declared(path) is True


def test_unreadable_path_is_not_declared(path: Path):
  path.mkdir(parents=True)  # a directory where the file should be
  assert ti.is_declared(path) is False


def test_declare_leaves_no_temporary_file(path: Path):
  ti.declare(True, path)
  assert [p.name for p in path.parent.iterdir()] == [ti.DECLARATION_NAME]


def test_params_entry_carries_the_declaration(path: Path):
  # initialize_params hands card a list of {key: value} dicts; opendbc's _initialize_mazda reads this key
  assert ti.params_entry(path) == {"MazdaTorqueInterceptor": False}
  ti.declare(True, path)
  assert ti.params_entry(path) == {"MazdaTorqueInterceptor": True}


def test_default_path_is_on_data_on_the_device():
  assert ti.default_path(agnos=True) == Path("/data/zoompilot_local") / ti.DECLARATION_NAME
  assert ti.default_path(agnos=False).name == ti.DECLARATION_NAME
  assert ti.default_path(agnos=False) != ti.default_path(agnos=True)
