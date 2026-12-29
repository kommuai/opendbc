from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.proton.carcontroller import CarController
import opendbc.car.proton.carcontroller as proton_carcontroller
from opendbc.car.proton.protoncan import proton_cruise_enabled, proton_should_send_acc_cmd
from opendbc.car.proton.values import CAR, CarControllerParams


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
