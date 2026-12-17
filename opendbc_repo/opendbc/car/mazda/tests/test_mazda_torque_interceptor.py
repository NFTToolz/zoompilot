"""
MoreTorque Torque Interceptor (TI1) on a legacy-firmware EPS, ported from MoreTorque's
mazda-master-0.10.0: the driver's declaration, the TI_FEEDBACK carstate reads, and the
CAM_LKAS2 request the controller sends, run closed-loop against the compiled panda.
"""
import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.mazda.carcontroller import CarController
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.conftest import DBC_NAME, car_params, car_params_sp, eps_fw, mazda_car_state, radar_fw, step
from opendbc.car.mazda.values import CAR, LKAS_LIMITS, TI_STATE, TK80_RADAR_FW, CarControllerParams, MazdaFlags, MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAM_LKAS = 0x243
CAM_LKAS2 = 0x249
TI_FEEDBACK = 0x24a
PANDA_DRIVER_SAMPLES = 6  # MAX_SAMPLE_VALS in safety/declarations.h
TI_SAFETY_PARAM = MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.TORQUE_INTERCEPTOR
TI_LONG_SAFETY_PARAM = TI_SAFETY_PARAM | MazdaSafetyFlags.LONG
# The owner's car: an Australian 2017 CX-9 on its stock legacy-firmware EPS with the TK80 radar,
# which is what offers openpilot longitudinal on this platform.
STOCK_CX9_FW = eps_fw(b'K070-3210X-C-00'.ljust(24, b'\x00')) + [radar_fw(sorted(TK80_RADAR_FW)[0].ljust(24, b'\x00'))]


def ti_car(candidate=CAR.MAZDA_CX9, params_list=None, alpha_long=False, car_fw=None):
  """CarParams as card builds them: get_params, get_params_sp, then the driver's toggles."""
  if params_list is None:
    params_list = [{"MazdaTorqueInterceptor": True}]  # params.get returns a bool on the device
  CP = car_params(candidate, alpha_long=alpha_long, car_fw=car_fw)
  CP_SP = car_params_sp(CP, candidate, alpha_long=alpha_long, car_fw=car_fw)
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return CP, CP_SP


def decode(addr, dat, bus):
  name = {CAM_LKAS: "CAM_LKAS", CAM_LKAS2: "CAM_LKAS2"}[addr]
  cp = CANParser(DBC_NAME, [(name, math.nan)], bus)
  cp.update([(0, [(addr, dat, bus)])])
  return dict(cp.vl[name])


class TestDeclaration:
  @pytest.mark.parametrize("declared", [True, "1", 1])
  def test_legacy_eps_takes_the_ti(self, declared):
    CP, _ = ti_car(params_list=[{"MazdaTorqueInterceptor": declared}])
    assert CP.flags & MazdaFlags.LEGACY_FW_EPS
    assert CP.flags & MazdaFlags.TORQUE_INTERCEPTOR
    assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.TORQUE_INTERCEPTOR
    # the EPS bit stays: the panda runs the same measured envelope
    assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.EPS_HW
    # the TI steers through the assist path: no 45 kph floor
    assert CP.minSteerSpeed == 0.

  @pytest.mark.parametrize("params_list", [[], [{"MazdaTorqueInterceptor": False}], [{"MazdaTorqueInterceptor": "0"}]])
  def test_not_declared_changes_nothing(self, params_list):
    CP, _ = ti_car(params_list=params_list)
    assert not CP.flags & MazdaFlags.TORQUE_INTERCEPTOR
    assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.TORQUE_INTERCEPTOR
    assert CP.minSteerSpeed == pytest.approx(LKAS_LIMITS.DISABLE_SPEED * CV.KPH_TO_MS)

  @pytest.mark.parametrize("alpha_long", [False, True])
  def test_steer_to_zero_eps_never_takes_it(self, alpha_long):
    CP, _ = ti_car(CAR.MAZDA_CX5_2022, alpha_long=alpha_long)
    assert not CP.flags & MazdaFlags.TORQUE_INTERCEPTOR
    assert not CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.TORQUE_INTERCEPTOR

  def test_takes_the_ti_with_alpha_long(self):
    # openpilot longitudinal on the TK80 radar and the TI's lateral are independent: both stay on,
    # and the panda gets both bits.
    CP, _ = ti_car(alpha_long=True, car_fw=STOCK_CX9_FW)
    assert CP.openpilotLongitudinalControl
    assert CP.flags & MazdaFlags.LEGACY_FW_EPS
    assert CP.flags & MazdaFlags.TORQUE_INTERCEPTOR
    assert CP.safetyConfigs[0].safetyParam & TI_LONG_SAFETY_PARAM == TI_LONG_SAFETY_PARAM
    assert CP.minSteerSpeed == 0.

  def test_feedback_is_required_alive(self):
    CP, CP_SP = ti_car()
    parsers = CarInterface.CarState.get_can_parsers(CP, CP_SP)
    assert parsers[Bus.body].bus == 1
    assert not parsers[Bus.body].message_states[TI_FEEDBACK].ignore_alive
    # and there is no bus 1 parser without the TI
    CP, CP_SP = ti_car(params_list=[])
    assert Bus.body not in CarInterface.CarState.get_can_parsers(CP, CP_SP)


class TiRig:
  """A TI-declared CX-9 2016-20 fed frame by frame through the real CarInterface."""

  def __init__(self):
    CP, CP_SP = ti_car()
    self.CI = CarInterface(CP, CP_SP)
    self.packer = CANPacker(DBC_NAME)
    self.frame = 0

  def step(self, ti_torque=0, state=TI_STATE.RUN, version=2, ramp_down=0, eps_torque=0, blocked=0, speed_kph=20.):
    self.frame += 1
    msgs = [
      self.packer.make_can_msg("TI_FEEDBACK", 1, {"TI_TORQUE_SENSOR": ti_torque, "STATE": state,
                                                  "VERSION_NUMBER": version, "RAMP_DOWN": ramp_down}),
      self.packer.make_can_msg("STEER_TORQUE", 0, {"STEER_TORQUE_SENSOR": eps_torque}),
      self.packer.make_can_msg("STEER_RATE", 0, {"LKAS_BLOCK": blocked}),
      self.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": speed_kph}),
      self.packer.make_can_msg("WHEEL_SPEEDS", 0, {"FL": speed_kph, "FR": speed_kph, "RL": speed_kph, "RR": speed_kph}),
    ]
    ret, _ = self.CI.update([(int(self.frame * DT_CTRL * 1e9), msgs)])
    return ret


class TestCarState:
  def test_driver_torque_is_the_tis(self):
    rig = TiRig()
    ret = None
    for _ in range(10):
      ret = rig.step(ti_torque=20, eps_torque=-60)
    assert ret.steeringTorque == 20
    assert ret.steeringPressed  # 20 > TI_STEER_THRESHOLD, past the 5-frame debounce

  def test_small_ti_torque_is_not_pressed(self):
    rig = TiRig()
    ret = None
    for _ in range(10):
      ret = rig.step(ti_torque=LKAS_LIMITS.TI_STEER_THRESHOLD, eps_torque=80)
    assert not ret.steeringPressed

  @pytest.mark.parametrize("state, version, ramp_down, allowed", [
    (TI_STATE.RUN, 2, 0, True),
    (TI_STATE.RUN, 2, 1, False),        # ramping down
    (TI_STATE.RUN, 1, 1, True),         # version 1 has no RAMP_DOWN
    (TI_STATE.DRIVER_OVER, 2, 0, False),
    (TI_STATE.OFF, 2, 0, False),
    (TI_STATE.DISCOVER, 2, 0, False),
  ])
  def test_ti_lkas_allowed(self, state, version, ramp_down, allowed):
    rig = TiRig()
    rig.step(state=state, version=version, ramp_down=ramp_down)
    assert rig.CI.CS.ti_lkas_allowed == allowed

  @pytest.mark.parametrize("speed_kph", [5., 30., 80.])
  def test_no_speed_floor(self, speed_kph):
    rig = TiRig()
    ret = rig.step(speed_kph=speed_kph)
    assert rig.CI.CS.lkas_allowed_speed
    assert not ret.lowSpeedAlert

  @pytest.mark.parametrize("state, blocked, fault", [
    (TI_STATE.RUN, 1, False),   # the EPS's floor or lockout: the TI steers through it
    (TI_STATE.RUN, 0, False),
    (TI_STATE.OFF, 1, True),    # nothing steers through the block
    (TI_STATE.OFF, 0, False),   # the EPS's own LKAS still steers
  ])
  def test_lkas_block_is_a_fault_only_without_the_ti(self, state, blocked, fault):
    rig = TiRig()
    for _ in range(3):
      ret = rig.step(state=state, blocked=blocked)
    assert ret.steerFaultTemporary == fault


class Panda:
  """The compiled safety model in TI mode, controls allowed. Each frame the TI reports the driver,
  then the panda judges our 0x243 and the CAM_LKAS2 behind it, in the order we send them."""

  def __init__(self, safety_param=TI_SAFETY_PARAM):
    self.safety = libsafety_py.libsafety
    self.packer = CANPacker(DBC_NAME)
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, safety_param)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    for _ in range(PANDA_DRIVER_SAMPLES):
      self.driver(0, 0)

  def driver(self, frame_idx, torque):
    self.safety.set_timer(frame_idx * 10_000)
    addr, dat, bus = self.packer.make_can_msg("TI_FEEDBACK", 1, {"TI_TORQUE_SENSOR": torque})
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def tx(self, addr, dat, bus) -> bool:
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))


def controller():
  CP, CP_SP = ti_car()
  cc = CarController({Bus.pt: DBC_NAME}, CP, CP_SP)
  cs = mazda_car_state(CP, CP_SP)
  return cc, cs


class TestController:
  def test_no_ti_frame_without_the_ti(self):
    CP, CP_SP = ti_car(params_list=[])
    cc = CarController({Bus.pt: DBC_NAME}, CP, CP_SP)
    cs = mazda_car_state(CP, CP_SP)
    _, sends = step(cc, cs, lat_active=True, torque=0.5, v_ego=10.)
    assert not [s for s in sends if s[0] == CAM_LKAS2]

  def test_ti_frame_follows_the_steering_frame(self):
    cc, cs = controller()
    cs.ti_lkas_allowed = True
    _, sends = step(cc, cs, lat_active=True, torque=0.5, v_ego=10.)
    addrs = [(a, b) for a, _, b in sends]
    assert addrs.index((CAM_LKAS2, 1)) == addrs.index((CAM_LKAS, 0)) + 1
    assert addrs.count((CAM_LKAS2, 1)) == 1

  def test_zero_while_the_ti_is_not_running(self):
    cc, cs = controller()
    cs.ti_lkas_allowed = False
    for _ in range(30):
      _, sends = step(cc, cs, lat_active=True, torque=1.0, v_ego=10.)
    lkas = decode(*next(s for s in sends if s[0] == CAM_LKAS))
    ti = decode(*next(s for s in sends if s[0] == CAM_LKAS2))
    assert lkas["LKAS_REQUEST"] != 0
    assert ti["LKAS_REQUEST"] == 0 and ti["CHKSUM"] == 0
    assert ti["KEY"] == CarControllerParams.TI_KEY

  def test_ti_ramps_in_when_the_ti_starts_running(self):
    # the 0x243 is already well into a turn when the TI starts (or leaves RAMP_DOWN): the TI's
    # request rises by TI_STEER_DELTA_UP a frame, never jumps to the 0x243's torque
    cc, cs = controller()
    cs.ti_lkas_allowed = False
    for _ in range(60):
      step(cc, cs, lat_active=True, torque=1.0, v_ego=10.)
    cs.ti_lkas_allowed = True
    last = 0
    for _ in range(20):
      _, sends = step(cc, cs, lat_active=True, torque=1.0, v_ego=10.)
      lkas = decode(*next(s for s in sends if s[0] == CAM_LKAS))["LKAS_REQUEST"]
      ti = decode(*next(s for s in sends if s[0] == CAM_LKAS2))["LKAS_REQUEST"]
      assert lkas > 2 * CarControllerParams.TI_STEER_DELTA_UP
      assert 0 < ti - last <= CarControllerParams.TI_STEER_DELTA_UP
      assert ti <= min(lkas, CarControllerParams.TI_STEER_MAX)
      last = ti

  def test_ti_ramp_restarts_after_a_refused_command(self):
    cc, cs = controller()
    cs.ti_lkas_allowed = True
    for _ in range(40):
      step(cc, cs, lat_active=True, torque=1.0, v_ego=10.)
    _, sends = step(cc, cs, lat_active=True, torque=1.0, v_ego=10., lkas_rejected=1)
    ti = decode(*next(s for s in sends if s[0] == CAM_LKAS2))["LKAS_REQUEST"]
    assert 0 <= ti <= CarControllerParams.TI_STEER_DELTA_UP

  @pytest.mark.parametrize("safety_param", [TI_SAFETY_PARAM, TI_LONG_SAFETY_PARAM])
  @pytest.mark.parametrize("driver", [0, 25, -40])
  def test_closed_loop_with_the_panda(self, driver, safety_param):
    # A full-authority sweep and back, with a driver on the wheel and the TI dropping out and back
    # in: every 0x243 and every CAM_LKAS2 the real controller emits passes the compiled panda in TI
    # mode, the TI request never exceeds the steering command clipped to TI_STEER_MAX, and it
    # rises by at most TI_STEER_DELTA_UP a frame.
    cc, cs = controller()
    cs.ti_lkas_allowed = True
    panda = Panda(safety_param)
    clipped = 0
    ti_last = 0
    for i in range(600):
      torque = math.sin(i / 60.)  # +-1.0 of STEER_MAX
      cs.ti_lkas_allowed = not (150 <= i < 190 or 400 <= i < 420)  # the TI ramping down and back
      panda.driver(i, driver)
      _, sends = step(cc, cs, lat_active=True, torque=torque, v_ego=12., driver_torque=driver)
      lkas = next(s for s in sends if s[0] == CAM_LKAS)
      ti = next(s for s in sends if s[0] == CAM_LKAS2)
      assert panda.tx(*lkas), f"frame {i}: 0x243 refused"
      assert panda.tx(*ti), f"frame {i}: CAM_LKAS2 refused"
      request = decode(*lkas)["LKAS_REQUEST"]
      ti_request = decode(*ti)["LKAS_REQUEST"]
      mirror = max(-CarControllerParams.TI_STEER_MAX, min(CarControllerParams.TI_STEER_MAX, request))
      assert min(0, mirror) <= ti_request <= max(0, mirror), f"frame {i}: {ti_request} outside {mirror}"
      assert min(0, ti_last) - CarControllerParams.TI_STEER_DELTA_UP <= ti_request <= \
             max(0, ti_last) + CarControllerParams.TI_STEER_DELTA_UP, f"frame {i}: {ti_last} -> {ti_request}"
      if not cs.ti_lkas_allowed:
        assert ti_request == 0
      ti_last = ti_request
      clipped += abs(request) > CarControllerParams.TI_STEER_MAX
    if driver == 0:
      assert clipped > 0, "the sweep should reach past the TI envelope"
