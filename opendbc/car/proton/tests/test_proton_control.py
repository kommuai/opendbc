from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.proton.carcontroller import CarController
import opendbc.car.proton.carcontroller as proton_carcontroller
from opendbc.car.proton.protoncan import create_acc_cmd, proton_cruise_enabled, proton_should_send_acc_cmd
from opendbc.car.proton.values import CAR, CarControllerParams
from opendbc.can.dbc import DBC


def test_proton_driver_torque_limiter_uses_raw_signal_scale():
  raw_torque_full_scale = (1 << 10) - 1
  for car in (CAR.PROTON_X50, CAR.PROTON_S70, CAR.PROTON_X70, CAR.PROTON_X90):
    limits = CarControllerParams(SimpleNamespace(carFingerprint=car))
    expected_delta = (3, 8) if car == CAR.PROTON_X90 else (6, 35)
    assert (limits.STEER_DELTA_UP, limits.STEER_DELTA_DOWN) == expected_delta
    assert limits.STEER_DRIVER_FACTOR * (1 << 10) == 30
    assert apply_driver_steer_torque_limits(-100, 0, raw_torque_full_scale, limits) < 0
    assert apply_driver_steer_torque_limits(100, 0, -raw_torque_full_scale, limits) > 0


def test_proton_driver_torque_curve_has_smooth_override():
  limits = CarControllerParams(SimpleNamespace(carFingerprint=CAR.PROTON_X50))
  limits.STEER_DELTA_UP = limits.STEER_DELTA_DOWN = 2 * limits.STEER_MAX
  driver_torques = (0, 100, 150, 200, 250, 300, 350, 400, 450)

  opposing_outputs = [
    abs(apply_driver_steer_torque_limits(-limits.STEER_MAX, -limits.STEER_MAX, limits.driver_torque_for_limiter(torque), limits))
    for torque in driver_torques
  ]
  assert opposing_outputs == sorted(opposing_outputs, reverse=True)
  assert opposing_outputs[1] > 0.98 * limits.STEER_MAX
  assert opposing_outputs[-2:] == [0, 0]


def test_proton_steer_limiter_uses_measured_torque_directly():
  controller = object.__new__(CarController)
  controller.params = CarControllerParams(SimpleNamespace(carFingerprint=CAR.PROTON_X50))
  controller.last_steer = 0
  controller.prev_steer_enabled = False
  controller.last_steer_disable = 0.0
  car_control = SimpleNamespace(actuators=SimpleNamespace(torque=0.5), latActive=True)
  car_state = SimpleNamespace(stock_ldp_cmd=0, out=SimpleNamespace(steeringTorque=100))
  with patch.object(proton_carcontroller, "apply_driver_steer_torque_limits", wraps=apply_driver_steer_torque_limits) as limiter:
    apply_steer, _, _ = controller._compute_steer(car_control, car_state)
    assert limiter.call_args.args[2] == controller.params.driver_torque_for_limiter(car_state.out.steeringTorque)
    assert apply_steer == 6


def test_proton_cruise_engagement_uses_request_signals():
  assert not proton_cruise_enabled(0, 0)
  assert proton_cruise_enabled(1, 0)
  assert proton_cruise_enabled(0, 1)
  assert proton_cruise_enabled(1, 1)


def test_inactive_longitudinal_control_does_not_send_acc_cmd():
  assert not proton_should_send_acc_cmd(False, False)
  assert proton_should_send_acc_cmd(True, False)
  assert proton_should_send_acc_cmd(False, True)
  assert proton_should_send_acc_cmd(True, True)


def _stock_acc_values():
  return {
    "ACC_REQ": 1, "CMD": -31, "CMD_AUX_1": -32, "CMD_AUX_2": -28,
    "SET_ME_1": 1, "ACC_AUX_BYTE": 121, "STANDSTILL_REQ": 1,
    "STATIONARY": 1, "UNKNOWN1": 1, "ACC_MOTION_MODE": 5,
    "ACCEL_ALLOWED": 1, "BRAKE_ENGAGED": 0, "RISING_ENGAGE": 0,
  }


class _AccPacker:
  def __init__(self):
    self.dbc = DBC("proton_general_pt")

  def make_can_msg(self, name, bus, values):
    assert (name, bus) == ("ACC_CMD", 0)
    return values


def test_proton_acc_aux_commands_follow_generated_cmd():
  stock = _stock_acc_values()
  packer = _AccPacker()

  moving = create_acc_cmd(packer, 32, True, False, False, stock)
  assert (moving["CMD"], moving["CMD_AUX_1"], moving["CMD_AUX_2"]) == (32, 32, 32)

  gas_override = create_acc_cmd(packer, 32, False, True, False, stock)
  assert (gas_override["CMD"], gas_override["CMD_AUX_1"], gas_override["CMD_AUX_2"]) == (-31, -31, -31)

  standstill = create_acc_cmd(packer, 32, True, False, True, stock)
  assert (standstill["CMD"], standstill["CMD_AUX_1"], standstill["CMD_AUX_2"]) == (-31, -31, -31)


def test_proton_motion_mode_uses_dbc_quantized_command():
  packer = _AccPacker()
  stock = _stock_acc_values()

  for cmd in (-0.49, 0.49):
    values = create_acc_cmd(packer, cmd, True, False, False, stock)
    assert values["ACC_MOTION_MODE"] == 1

  assert create_acc_cmd(packer, 0.51, True, False, False, stock)["ACC_MOTION_MODE"] == 6
