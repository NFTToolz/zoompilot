"""
The driver's declaration that a MoreTorque Torque Interceptor (TI1) is fitted.

The fingerprint cannot see a TI, so the driver declares it. The prebuilt release compiles its list of
Params keys into libparams_c.so, so a new key cannot be added without rebuilding that library: the
declaration lives in a file of its own on /data instead, read by card at startup and written by the
steering panel's switch. Only the exact content "1" declares a TI; anything else, including a missing or
unreadable file, leaves the car as it is without one.
"""
import os
import tempfile
from pathlib import Path

DECLARATION_NAME = "MazdaTorqueInterceptor"
# opendbc's _initialize_mazda reads the declaration under this key (sunnypilot/car/interfaces.py)
PARAMS_KEY = "MazdaTorqueInterceptor"
DEVICE_DIR = Path("/data/zoompilot_local")


def default_path(agnos: bool | None = None) -> Path:
  if agnos is None:
    agnos = os.path.isfile("/AGNOS")
  if agnos:
    return DEVICE_DIR / DECLARATION_NAME
  return Path.home() / ".comma" / "zoompilot_local" / DECLARATION_NAME


def is_declared(path: Path | None = None) -> bool:
  path = path or default_path()
  try:
    return path.read_text().strip() == "1"
  except (OSError, UnicodeDecodeError):
    return False


def declare(on: bool, path: Path | None = None) -> None:
  """Write the declaration atomically, so card never reads a half-written file."""
  path = path or default_path()
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp_name = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
  try:
    with os.fdopen(fd, "w") as f:
      f.write("1" if on else "0")
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp_name, path)
  except BaseException:
    Path(tmp_name).unlink(missing_ok=True)
    raise


def params_entry(path: Path | None = None) -> dict[str, bool]:
  """The declaration as one of the {key: value} dicts initialize_params hands to card."""
  return {PARAMS_KEY: is_declared(path)}
