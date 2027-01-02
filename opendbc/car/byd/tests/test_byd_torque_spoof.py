#!/usr/bin/env python3
import unittest
from unittest.mock import patch

from opendbc.car import Bus

from opendbc.car.byd import bydcan as cam_lka_can
from opendbc.car.byd.carcontroller_cam_lka import CarController as CamLkaCarController
from opendbc.car.byd.interface import BYD_CONTROL_PROFILES, CarInterface
from opendbc.car.byd.values import CAR, CANBUS, DBC, PLATFORM_CAM_LKA, BydSafetyParam
from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.structs import CarParams


TORQUE_SPOOF_SAFETY_PARAMS = {
  CAR.BYD_ATTO_3: BydSafetyParam.ATTO_3,
  CAR.BYD_M6: BydSafetyParam.CAM_LKA_OP_LONG,
  CAR.BYD_SEAL: BydSafetyParam.STOCK_ACC,
  CAR.BYD_SEALION7: BydSafetyParam.STOCK_ACC,
  CAR.BYD_SEAL6: BydSafetyParam.CAM_LKA_OP_LONG,
  CAR.BYD_SHARK: BydSafetyParam.STOCK_ACC,
  CAR.BYD_ATTO3_ULTRA: BydSafetyParam.STOCK_ACC,
}


class TestBydTorqueSpoof(unittest.TestCase):
  def test_all_camera_lka_profiles_block_stock_pt_torque_forwarding(self):
    self.assertEqual(set(PLATFORM_CAM_LKA), set(TORQUE_SPOOF_SAFETY_PARAMS))
    safety = libsafety_py.libsafety

    for car, expected_param in TORQUE_SPOOF_SAFETY_PARAMS.items():
      with self.subTest(car=car):
        CP = CarInterface.get_params(car, {}, [], False, False, False)
        self.assertEqual(expected_param, CP.safetyConfigs[0].safetyParam)
        self.assertEqual(expected_param, BYD_CONTROL_PROFILES[car].safety_param)
        self.assertIs(CamLkaCarController, BYD_CONTROL_PROFILES[car].controller_class)

        safety.set_safety_hooks(CarParams.SafetyModel.byd, int(expected_param))
        self.assertEqual(-1, safety.safety_fwd_hook(CANBUS.main_bus, 0x1FC))

    # The separate Song Plus MPC-LKA safety profile does not enable this spoof.
    safety.set_safety_hooks(CarParams.SafetyModel.byd, int(BYD_CONTROL_PROFILES[CAR.BYD_SONG_PLUS_DMI_21].safety_param))
    self.assertEqual(2, safety.safety_fwd_hook(CANBUS.main_bus, 0x1FC))

  def test_spoof_payload_holds_nonzero_torque_for_each_camera_lka_model(self):
    initial_spoof_state = {
      "current_torque_offset": 0.0,
      "target_torque": 8.0,
      "ramp_rate": 3.0,
      "max_torque": 10.0,
    }

    for car in PLATFORM_CAM_LKA:
      dbc = DBC[car][Bus.pt]
      with self.subTest(car=car, dbc=dbc), patch.object(cam_lka_can, "_torque_spoof_state", initial_spoof_state.copy()):
        packer = CANPacker(dbc)
        parser = CANParser(dbc, [("STEERING_TORQUE", 0)], CANBUS.cam_bus)

        msg = cam_lka_can.create_steering_torque_spoof_camera(packer, True, 0.0, True)
        self.assertEqual(0x1FC, msg[0])
        self.assertEqual(CANBUS.cam_bus, msg[2])

        parser.update([(0, [(msg[0], msg[1], msg[2])])])
        self.assertGreater(abs(parser.vl["STEERING_TORQUE"]["MAIN_TORQUE"]), 0.0)


if __name__ == "__main__":
  unittest.main()
