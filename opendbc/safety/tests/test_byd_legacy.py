#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common

ACC_MPC_STATE = 0x316
ACC_EPS_STATE = 0x318
ACC_CMD = 0x32E


class TestBydLegacySafety(common.CarSafetyTest, common.MotorTorqueSteeringSafetyTest):
  DBC = "byd_han_dmev_2020"
  SAFETY_MODEL = CarParams.SafetyModel.bydLegacy

  TX_MSGS = [[ACC_MPC_STATE, 0], [ACC_EPS_STATE, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (ACC_MPC_STATE,)}
  FWD_BLACKLISTED_ADDRS = {0: [ACC_EPS_STATE], 2: [ACC_MPC_STATE, ACC_CMD]}

  MAX_RATE_UP = 9
  MAX_RATE_DOWN = 9
  MAX_TORQUE_LOOKUP = [0], [300]
  MAX_RT_DELTA = 113
  MAX_TORQUE_ERROR = 80

  def _speed_msg(self, speed):
    # Panda reads a clean 16-bit kph*10 value from bytes 0-1 of 0x1F0.
    kph_x10 = int(round(max(speed, 0) * 3.6 * 10))
    dat = bytes([kph_x10 & 0xFF, (kph_x10 >> 8) & 0xFF]) + b"\x00" * 6
    return common.make_msg(0, 496, 8, dat)

  def _speed_msg_2(self, speed):
    return None

  def _user_gas_msg(self, gas):
    values = {"ReqThrottle": int(gas)}
    return self.packer.make_can_msg_safety("DRIVE_STATE", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrakePressed": 1 if brake else 0}
    return self.packer.make_can_msg_safety("DRIVE_STATE", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"AccState": 3 if enable else 0}
    return self.packer.make_can_msg_safety("ACC_HUD_ADAS", 0, values)

  def _torque_meas_msg(self, torque):
    # C reads MainTorque from bytes 1-2 of 0x318, matching the DBC 8|12 layout.
    values = {"MainTorque": torque}
    return self.packer.make_can_msg_safety("ACC_EPS_STATE", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Active": 1 if steer_req else 0}
    return self.packer.make_can_msg_safety("ACC_MPC_STATE", 0, values)

  def test_cruise_states(self):
    for state in range(8):
      self._rx(self._pcm_status_msg(False))
      values = {"AccState": state}
      self._rx(self.packer.make_can_msg_safety("ACC_HUD_ADAS", 0, values))
      self.assertEqual(state in (3, 5), self.safety.get_controls_allowed())

  def test_rx_hook_song_plus_eps_and_hud_buses(self):
    self.assertTrue(self._rx(self._torque_meas_msg(40)))
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())
    # Song Plus cruise is decoded from HUD on bus 0 only.
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("ACC_HUD_ADAS", 2, {"AccState": 3})))
    self.assertFalse(self.safety.get_controls_allowed())


if __name__ == "__main__":
  unittest.main()
