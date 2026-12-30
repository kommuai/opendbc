#!/usr/bin/env python3
import unittest

from opendbc.car.proton.protoncan import proton_checksum
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety


BUS_MAIN = 0
BUS_CAMERA = 2
ACC_CMD_ADDR = 417
ADAS_LKAS_ADDR = 432
ACC_BUTTONS_ADDR = 643
COUNTER_MESSAGES = ("ACC_CMD", "ADAS_LKAS", "PCM_BUTTONS", "ACC_BUTTONS", "WHEEL_SPEED")
CHECKSUM_MESSAGES = ("ACC_CMD", "ADAS_LKAS", "PCM_BUTTONS", "ACC_BUTTONS")
COUNTER_WRAP_TEST_FRAMES = 20
PCM_DISENGAGE_FRAMES = 5
BLOCK_WINDOW_FRAMES = 3


def _proton_checksum_fix(msg):
  addr, dat, bus = msg
  data = bytearray(dat)
  data[-1] = proton_checksum(addr, None, data)
  return addr, bytes(data), bus


class TestProtonSafety(unittest.TestCase):
  TX_MSGS = [
    [ADAS_LKAS_ADDR, BUS_MAIN], [ACC_CMD_ADDR, BUS_MAIN],
    [ACC_BUTTONS_ADDR, BUS_CAMERA], [336, BUS_CAMERA],
  ]

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.proton, 0)
    self.safety.init_tests()
    self.packer = CANPackerSafety("proton_general_pt")
    self._counters = {name: 0 for name in COUNTER_MESSAGES}

  def test_x50_ignition_line_flag_sticks_through_silent(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.proton, 2)
    self.assertTrue(self.safety.ignore_ignition_line)
    self.assertTrue(self.safety.ignore_ignition_line_sticky)

    self.safety.set_safety_hooks(CarParams.SafetyModel.silent, 0)
    self.assertFalse(self.safety.ignore_ignition_line)
    self.assertTrue(self.safety.ignore_ignition_line_sticky)

    self.safety.set_safety_hooks(CarParams.SafetyModel.proton, 0)
    self.assertFalse(self.safety.ignore_ignition_line)
    self.assertFalse(self.safety.ignore_ignition_line_sticky)

  def _rx(self, msg):
    return self.safety.safety_rx_hook(msg)

  def _tx(self, msg):
    return self.safety.safety_tx_hook(msg)

  def _pack(self, name: str, bus: int, values: dict):
    if name in COUNTER_MESSAGES:
      if "COUNTER" not in values:
        values = {**values, "COUNTER": self._counters[name]}
      self._counters[name] = (values["COUNTER"] + 1) % 16
      msg = self.packer.make_can_msg(name, bus, values)
      if name in CHECKSUM_MESSAGES:
        msg = _proton_checksum_fix(msg)
      return libsafety_py.make_CANPacket(msg[0], msg[2], msg[1])
    return self.packer.make_can_msg_safety(name, bus, values)

  def _acc_buttons(self, *, res=False, set_btn=False, cancel=False, bus=BUS_MAIN):
    return self._pack("ACC_BUTTONS", bus, {
      "RES_BUTTON": res,
      "SET_BUTTON": set_btn,
      "CRUISE_BTN": cancel,
    })

  def _acc_cmd(self, bus: int, *, acc_req=False, standstill=False, cruise_disabled=False, cmd=0):
    return self._pack("ACC_CMD", bus, {
      "ACC_REQ": acc_req,
      "STANDSTILL_REQ": standstill,
      "CRUISE_DISABLED": cruise_disabled,
      "CMD": cmd,
      "CMD_OFFSET1": cmd,
      "CMD_OFFSET2": cmd,
      "SET_ME_1": 1,
      "SET_ME_X6A": 0x6A,
    })

  def _adas_lkas(self, *, steer_req: bool, steer_cmd: int = 0):
    return self._pack("ADAS_LKAS", BUS_MAIN, {
      "LKAS_ENGAGED1": steer_req,
      "LKAS_LINE_ACTIVE": steer_req,
      "STEER_CMD": steer_cmd,
      "LKA_ENABLE": 1,
      "SET_ME_1": 1,
    })

  def _gas_pedal(self, data2: int):
    msg = self.packer.make_can_msg_safety("GAS_PEDAL", BUS_MAIN, {"APPS_1": 0})
    data = bytearray(msg[0].data)
    data[2] = data2 & 0xFF
    return libsafety_py.make_CANPacket(132, BUS_MAIN, bytes(data))

  def _parking_brake(self, pressed: bool):
    return self.packer.make_can_msg_safety("PARKING_BRAKE", BUS_MAIN, {"BRAKE_PRESSED": pressed})

  def _wheel_speed(self):
    return self._pack("WHEEL_SPEED", BUS_MAIN, {"WHEELSPEED_F": 0, "WHEELSPEED_B": 0})

  def test_acc_buttons_integrity(self):
    for _ in range(COUNTER_WRAP_TEST_FRAMES):
      self.assertTrue(self._rx(self._acc_buttons()))

    bad = self._acc_buttons()
    data = bytearray(bad.data[0:8])
    data[7] ^= 1
    self.assertFalse(self._rx(libsafety_py.make_CANPacket(ACC_BUTTONS_ADDR, BUS_MAIN, bytes(data))))

  def test_wheel_speed_counter(self):
    for _ in range(COUNTER_WRAP_TEST_FRAMES):
      self.assertTrue(self._rx(self._wheel_speed()))

  def test_rx_gas_pressed(self):
    self._rx(self._gas_pedal(0))
    self._rx(self._gas_pedal(10))

  def test_init_controls_not_allowed(self):
    self.assertFalse(self.safety.get_controls_allowed())

  def test_acc_buttons_enable_and_cancel(self):
    self._rx(self._acc_buttons(res=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._acc_buttons(cancel=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_pressed_disengages_controls(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._parking_brake(True)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_brake_pressed_prev())
    self._rx(self._parking_brake(False))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pcm_cruise_engagement(self):
    for _ in range(3):
      self._rx(self._acc_cmd(BUS_CAMERA, acc_req=True))
    self.assertTrue(self.safety.get_longitudinal_allowed())

  def test_pcm_cruise_debounce(self):
    self.assertTrue(self._rx(self._acc_cmd(BUS_CAMERA, acc_req=True)))
    for off_count in range(1, PCM_DISENGAGE_FRAMES + 1):
      with self.subTest(off_count=off_count):
        self.assertTrue(self._rx(self._acc_cmd(BUS_CAMERA)))
        self.assertEqual(self.safety.get_cruise_engaged_prev(), off_count < PCM_DISENGAGE_FRAMES)
        self.assertEqual(self.safety.get_longitudinal_allowed(), off_count < PCM_DISENGAGE_FRAMES)

  def test_adas_lkas_steer_consistency(self):
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=100)))
    bad = self._pack("ADAS_LKAS", BUS_MAIN, {
      "LKAS_ENGAGED1": True,
      "LKAS_LINE_ACTIVE": False,
      "STEER_CMD": 0,
      "LKA_ENABLE": 1,
      "SET_ME_1": 1,
    })
    self.assertFalse(self._tx(bad))

  def test_adas_lkas_zero_steer_when_inactive(self):
    self.assertFalse(self._tx(self._adas_lkas(steer_req=False, steer_cmd=50)))
    self.assertTrue(self._tx(self._adas_lkas(steer_req=False, steer_cmd=0)))

  def test_adas_lkas_steer_limit(self):
    self.assertFalse(self._tx(self._adas_lkas(steer_req=True, steer_cmd=600)))
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=500)))

  def test_acc_cmd_conflicting_flags_blocked(self):
    self.assertFalse(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=True)))

  def test_acc_cmd_allowed_when_consistent(self):
    self.assertTrue(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=False)))

  def test_acc_button_tx_only_allows_resume_or_cancel(self):
    self.assertTrue(self._tx(self._acc_buttons(res=True, bus=BUS_CAMERA)))
    self.assertTrue(self._tx(self._acc_buttons(cancel=True, bus=BUS_CAMERA)))
    self.assertFalse(self._tx(self._acc_buttons(set_btn=True, bus=BUS_CAMERA)))
    self.assertFalse(self._tx(self._acc_buttons(res=True, cancel=True, bus=BUS_CAMERA)))

  def test_stock_acc_button_frames_pass_through(self):
    self.assertEqual(2, self.safety.safety_fwd_hook(BUS_MAIN, ACC_BUTTONS_ADDR))

  def test_fwd_blocks_adas_lkas_after_device_tx(self):
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=100)))
    for _ in range(BLOCK_WINDOW_FRAMES):
      self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))

  def test_fwd_blocks_acc_cmd_after_device_tx(self):
    self.assertTrue(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=False)))
    for _ in range(BLOCK_WINDOW_FRAMES):
      self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))

  def test_valid_lkas_refreshes_forward_block(self):
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=100)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=101)))
    for _ in range(BLOCK_WINDOW_FRAMES):
      self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))

  def test_valid_acc_refreshes_forward_block(self):
    self.assertTrue(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=False)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertTrue(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=False)))
    for _ in range(BLOCK_WINDOW_FRAMES):
      self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))

  def test_lkas_and_acc_forward_blocks_are_independent(self):
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=100)))
    self.assertTrue(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=False)))

    for _ in range(BLOCK_WINDOW_FRAMES):
      self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    for _ in range(BLOCK_WINDOW_FRAMES):
      self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))

  def test_invalid_lkas_does_not_refresh_forward_block(self):
    self.assertTrue(self._tx(self._adas_lkas(steer_req=True, steer_cmd=100)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    bad = self._pack("ADAS_LKAS", BUS_MAIN, {
      "LKAS_ENGAGED1": True,
      "LKAS_LINE_ACTIVE": False,
      "STEER_CMD": 0,
    })
    self.assertFalse(self._tx(bad))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ADAS_LKAS_ADDR))

  def test_invalid_acc_does_not_refresh_forward_block(self):
    self.assertTrue(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=False)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertFalse(self._tx(self._acc_cmd(BUS_MAIN, acc_req=True, cruise_disabled=True)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertEqual(-1, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))
    self.assertEqual(0, self.safety.safety_fwd_hook(BUS_CAMERA, ACC_CMD_ADDR))

if __name__ == "__main__":
  unittest.main()
