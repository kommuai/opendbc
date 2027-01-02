#!/usr/bin/env python3
import unittest
from unittest.mock import patch

from opendbc.car import Bus

from opendbc.car.byd import bydcan
from opendbc.car.byd.carcontroller import CarController
from opendbc.car.byd.interface import BYD_CONTROL_PROFILES, CarInterface
from opendbc.car.byd.values import CAR, CANBUS, DBC, BYD_CAM_BUS_ACC_PLATFORMS, BydSafetyParam
from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.structs import CarParams


TORQUE_SPOOF_SAFETY_PARAMS = {
  CAR.BYD_ATTO_3: BydSafetyParam.ATTO_3,
  CAR.BYD_M6: BydSafetyParam.OP_LONG,
  CAR.BYD_SEAL: BydSafetyParam.STOCK_ACC,
  CAR.BYD_SEALION7: BydSafetyParam.STOCK_ACC,
  CAR.BYD_SEAL6: BydSafetyParam.OP_LONG,
  CAR.BYD_SHARK: BydSafetyParam.STOCK_ACC,
  CAR.BYD_ATTO3_ULTRA: BydSafetyParam.STOCK_ACC,
}


class TestBydTorqueSpoof(unittest.TestCase):
  def test_all_torque_spoof_profiles_block_stock_pt_torque_forwarding(self):
    self.assertEqual(set(BYD_CAM_BUS_ACC_PLATFORMS), set(TORQUE_SPOOF_SAFETY_PARAMS))
    safety = libsafety_py.libsafety

    for car, expected_param in TORQUE_SPOOF_SAFETY_PARAMS.items():
      with self.subTest(car=car):
        CP = CarInterface.get_params(car, {}, [], False, False, False)
        self.assertEqual(expected_param, CP.safetyConfigs[0].safetyParam)
        self.assertEqual(expected_param, BYD_CONTROL_PROFILES[car].safety_param)
        self.assertIs(CarController, BYD_CONTROL_PROFILES[car].controller_class)

        safety.set_safety_hooks(CarParams.SafetyModel.byd, int(expected_param))
        self.assertEqual(-1, safety.safety_fwd_hook(CANBUS.main_bus, 0x1FC))

    # Song Plus uses byd_legacy safety and does not enable camera torque spoof.
    safety.set_safety_hooks(CarParams.SafetyModel.bydLegacy, 0)
    self.assertEqual(2, safety.safety_fwd_hook(CANBUS.main_bus, 0x1FC))

  def test_spoof_payload_holds_nonzero_torque_for_each_bus_acc_platform(self):
    initial_spoof_state = {
      "current_torque_offset": 0.0,
      "target_torque": 8.0,
      "ramp_rate": 3.0,
      "max_torque": 10.0,
    }

    for car in BYD_CAM_BUS_ACC_PLATFORMS:
      dbc = DBC[car][Bus.pt]
      with self.subTest(car=car, dbc=dbc), patch.object(bydcan, "_torque_spoof_state", initial_spoof_state.copy()):
        packer = CANPacker(dbc)
        parser = CANParser(dbc, [("STEERING_TORQUE", 0)], CANBUS.cam_bus)

        msg = bydcan.create_steering_torque_spoof_camera(packer, True, 0.0, True)
        self.assertEqual(0x1FC, msg[0])
        self.assertEqual(CANBUS.cam_bus, msg[2])

        parser.update([(0, [(msg[0], msg[1], msg[2])])])
        self.assertGreater(abs(parser.vl["STEERING_TORQUE"]["MAIN_TORQUE"]), 0.0)


if __name__ == "__main__":
  unittest.main()