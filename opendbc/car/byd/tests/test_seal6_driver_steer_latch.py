#!/usr/bin/env python3
import unittest

from opendbc.car.byd.driver_steer_latch import DriverSteerTorqueLatch


class TestSeal6DriverSteerLatch(unittest.TestCase):
  def test_requires_sustained_enter_before_pressed(self):
    latch = DriverSteerTorqueLatch()
    for _ in range(DriverSteerTorqueLatch.ENTER_FRAMES - 1):
      pressed, _ = latch.update(30.0, True)
      self.assertFalse(pressed)
    pressed, _ = latch.update(30.0, True)
    self.assertTrue(pressed)

  def test_exit_clears_after_low_torque_hold(self):
    latch = DriverSteerTorqueLatch()
    for _ in range(DriverSteerTorqueLatch.ENTER_FRAMES):
      latch.update(30.0, True)
    for _ in range(DriverSteerTorqueLatch.EXIT_FRAMES - 1):
      pressed, _ = latch.update(2.0, True)
      self.assertTrue(pressed)
    pressed, _ = latch.update(2.0, True)
    self.assertFalse(pressed)

  def test_disengage_after_sustained_high_torque(self):
    latch = DriverSteerTorqueLatch()
    disengage = False
    for _ in range(DriverSteerTorqueLatch.DISENGAGE_HOLD_FRAMES):
      _, disengage = latch.update(30.0, True)
    self.assertTrue(disengage)

  def test_disabled_resets_state(self):
    latch = DriverSteerTorqueLatch()
    for _ in range(DriverSteerTorqueLatch.ENTER_FRAMES):
      latch.update(30.0, True)
    pressed, disengage = latch.update(30.0, False)
    self.assertFalse(pressed)
    self.assertFalse(disengage)
    pressed, _ = latch.update(30.0, True)
    self.assertFalse(pressed)


if __name__ == "__main__":
  unittest.main()