#!/usr/bin/env python3
"""Regression coverage for BYD Seal stock-ACC stop-and-go and steer limits."""
import unittest
from pathlib import Path

from opendbc.can.packer import CANPacker
from opendbc.car.byd.bydcan import create_resume_sequence
from opendbc.car.byd.carcontroller import CarController, get_safety_CP
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.interface import CarInterface
from opendbc.car import Bus
from opendbc.car.byd.values import CAR, CANBUS, DBC, CarControllerParams
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.logreader import LogReader
from opendbc.car.structs import CarParams
from opendbc.car.tests.ci_route_layout import local_segment_log
from opendbc.car.tests.test_models import normalize_can_buses
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

SEAL_ROUTE = "83cf07d8da9fe263/2026-11-23--03-50-12"
SEAL_CI_SEGMENT = 18
SEAL_SNG_SEGMENT = 16
SEAL_FACTOR = 0.6336
PCM_BUTTONS = 0x3B0
WHEEL_SPEED = 496
STEER_ANGLE = 287
UPLOAD_RLOG = Path("/home/kommu/data2/upload/83cf07d8da9fe263")


def _seal_rlog(segment: int) -> Path | None:
  local = local_segment_log(SEAL_ROUTE, segment)
  if local is not None:
    return local
  upload = UPLOAD_RLOG / f"83cf07d8da9fe263---2026-11-23--03-50-12--{segment}---rlog.zst"
  return upload if upload.is_file() else None


def _can_batches(path: Path):
  batches = []
  for msg in LogReader(str(path), only_union_types=True, sort_by_time=True):
    if msg.which() == "can":
      batches.append((msg.logMonoTime, [CanData(c.address, c.dat, c.src) for c in msg.can]))
  raw_can_keys = {(msg.address, msg.src) for _, frames in batches for msg in frames if msg.src < 128}
  for batch in batches:
    yield batch, normalize_can_buses(batch, raw_can_keys), raw_can_keys


def _rx_panda(safety, frames, raw_can_keys):
  for msg in frames:
    if msg.src < 64:
      safety.safety_rx_hook(libsafety_py.make_CANPacket(msg.address, msg.src % 4, msg.dat))
  relay_malfunction = safety.get_relay_malfunction()
  for msg in frames:
    if msg.src >= 128 and (msg.address, msg.src % 128) not in raw_can_keys:
      safety.safety_rx_hook(libsafety_py.make_CANPacket(msg.address, msg.src % 4, msg.dat))
  safety.set_relay_malfunction(relay_malfunction)


class TestSealSngSteer(unittest.TestCase):
  @staticmethod
  def _byd_cs(ci):
    assert isinstance(ci.CS, CarState)
    return ci.CS

  @classmethod
  def setUpClass(cls):
    cls.CP = CarInterface.get_params(CAR.BYD_SEAL, {}, [], False, False, False)
    cls.VM = VehicleModel(get_safety_CP("BYD_SEAL"))

  def _safety(self):
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(CarParams.SafetyModel.byd, int(self.CP.safetyConfigs[0].safetyParam))
    safety.init_tests()
    return safety

  def test_card_batches_capture_idle_pcm_for_sng(self):
    idle = bytes([0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00])
    pressed = bytes([0x1B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00])
    CI = CarInterface(self.CP)

    CI.update([(1, [CanData(PCM_BUTTONS, idle, CANBUS.main_bus)])])
    self.assertEqual(idle, self._byd_cs(CI).sng_pcm_idle)

    CI.update([(2, [(PCM_BUTTONS, idle, CANBUS.main_bus)])])
    self.assertEqual(idle, self._byd_cs(CI).sng_pcm_idle)

    CI.update([(3, [CanData(PCM_BUTTONS, pressed, CANBUS.main_bus)])])
    self.assertEqual(idle, self._byd_cs(CI).sng_pcm_idle)

    packer = CANPacker(DBC[CAR.BYD_SEAL][Bus.pt])
    resume = create_resume_sequence(packer, self._byd_cs(CI).sng_pcm_idle, CANBUS.main_bus)
    self.assertIsNotNone(resume)
    self.assertEqual(3, len(resume))
    for addr, dat, bus in resume:
      self.assertEqual(PCM_BUTTONS, addr)
      self.assertEqual(CANBUS.main_bus, bus)
      self.assertEqual(0x18, dat[0] & 0x18)

  def test_controller_and_panda_share_calibrated_steer_envelope(self):
    speed = 16.7
    raw_speed = speed / SEAL_FACTOR
    max_cal = get_max_angle_vm(speed, self.VM, CarControllerParams)
    max_raw = get_max_angle_vm(raw_speed, self.VM, CarControllerParams)
    self.assertGreater(max_cal, max_raw + 1.0)

    safety = self._safety()
    packer = CANPacker(DBC[CAR.BYD_SEAL][Bus.pt])
    raw_kph = raw_speed * 3.6
    for _ in range(10):
      safety.safety_rx_hook(libsafety_py.make_CANPacket(
        WHEEL_SPEED, 0, packer.make_can_msg("WHEEL_SPEED", 0, {
          "WHEELSPEED_FL": raw_kph, "WHEELSPEED_FR": raw_kph,
          "WHEELSPEED_BL": raw_kph, "WHEELSPEED_BR": raw_kph,
        })[1],
      ))
    safety.safety_rx_hook(libsafety_py.make_CANPacket(
      STEER_ANGLE, 0, packer.make_can_msg("STEER_MODULE_2", 0, {"STEER_ANGLE_2": 0.0})[1],
    ))
    safety.set_controls_allowed(True)

    between = (max_cal + max_raw) / 2.0
    safety.set_desired_angle_last(int(round(between * 10)))
    cmd = packer.make_can_msg("STEERING_MODULE_ADAS", 0, {
      "STEER_REQ": 1, "EPS_OK": 0, "STEER_ANGLE": between,
      "SET_ME_X01": 1, "SET_ME_XE": 0xB, "SET_ME_FF": 0xFF, "SET_ME_F": 0xF,
      "SET_ME_1_1": 1, "SET_ME_1_2": 1, "UNKNOWN": 2773,
    })
    self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(cmd[0], cmd[2], cmd[1])))

    controller = CarController.__new__(CarController)
    controller.last_apply_angle = max_cal
    controller.VM = self.VM
    controller.CP = self.CP
    state = type("State", (), {"out": type("Out", (), {
      "steeringAngleDeg": max_cal, "vEgoRaw": speed, "vEgo": speed,
    })()})()
    actuators = type("Actuators", (), {"steeringAngleDeg": 80.0})()
    safe_angle, limited = controller._compute_apply_angle(state, actuators, True)
    self.assertTrue(limited)
    self.assertLessEqual(abs(safe_angle), max_cal + 0.2)
    self.assertGreater(abs(safe_angle), max_raw - 0.05)
    safety.set_desired_angle_last(int(round(safe_angle * 10)))
    cmd = packer.make_can_msg("STEERING_MODULE_ADAS", 0, {
      "STEER_REQ": 1, "EPS_OK": 0, "STEER_ANGLE": safe_angle,
      "SET_ME_X01": 1, "SET_ME_XE": 0xB, "SET_ME_FF": 0xFF, "SET_ME_F": 0xF,
      "SET_ME_1_1": 1, "SET_ME_1_2": 1, "UNKNOWN": 2773,
    })
    self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(cmd[0], cmd[2], cmd[1])))

  def test_seal_ci_route_speed_matches_panda_and_captures_sng_idle(self):
    path = _seal_rlog(SEAL_CI_SEGMENT)
    if path is None:
      self.skipTest("Seal CI route segment is not on disk")

    CI = CarInterface(self.CP)
    safety = self._safety()
    idle_seen = False
    speed_checked = 0
    speed_mismatch = 0
    start_ts = None

    for raw_batch, (ts, frames), raw_can_keys in _can_batches(path):
      if start_ts is None:
        start_ts = ts
      safety.set_timer(int((ts - start_ts) / 1e3))
      CS = CI.update([(ts, frames)])
      if self._byd_cs(CI).sng_pcm_idle:
        idle_seen = True
      _rx_panda(safety, raw_batch[1], raw_can_keys)
      safety.safety_tick()
      if safety.get_vehicle_speed_min() > 0 or safety.get_vehicle_speed_max() > 0:
        speed_checked += 1
        if CS.vEgoRaw > safety.get_vehicle_speed_max() + 1e-3 or CS.vEgoRaw < safety.get_vehicle_speed_min() - 1e-3:
          speed_mismatch += 1

    self.assertTrue(idle_seen, "Seal route never captured idle PCM_BUTTONS for SNG")
    self.assertGreater(speed_checked, 100)
    self.assertEqual(0, speed_mismatch, f"Seal CarState/panda speed mismatch on {speed_mismatch} frames")

  def test_seal_route_allows_sng_resume_while_acc_holds_stop(self):
    path = _seal_rlog(SEAL_SNG_SEGMENT)
    if path is None:
      self.skipTest("Seal stop-and-go segment is not on disk")

    CI = CarInterface(self.CP)
    safety = self._safety()
    resume_windows = 0
    blocked = 0
    idle = None
    start_ts = None

    for raw_batch, (ts, frames), raw_can_keys in _can_batches(path):
      if start_ts is None:
        start_ts = ts
      safety.set_timer(int((ts - start_ts) / 1e3))
      CI.update([(ts, frames)])
      if self._byd_cs(CI).sng_pcm_idle:
        idle = self._byd_cs(CI).sng_pcm_idle
      _rx_panda(safety, raw_batch[1], raw_can_keys)
      safety.safety_tick()

      if idle is None:
        continue
      stopped_acc = (not safety.get_vehicle_moving()) and (not safety.get_brake_pressed_prev()) and safety.get_cruise_engaged_prev()
      if stopped_acc:
        resume = bytearray(idle)
        resume[0] |= 0x18
        safety.set_relay_malfunction(False)
        allowed = safety.safety_tx_hook(libsafety_py.make_CANPacket(PCM_BUTTONS, 0, bytes(resume)))
        resume_windows += 1
        if not allowed:
          blocked += 1

    self.assertGreater(resume_windows, 50, "Seal SNG segment never reached ACC standstill")
    self.assertEqual(0, blocked, f"panda blocked {blocked}/{resume_windows} Seal SET+RES resume frames")


if __name__ == "__main__":
  unittest.main()
