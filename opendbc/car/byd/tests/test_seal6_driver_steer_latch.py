#!/usr/bin/env python3
import unittest

from opendbc.car.byd.driver_steer_latch import DriverSteerTorqueLatch


class TestSeal6DriverSteerLatch(unittest.TestCase):
  def test_requires_sustained_enter_before_pressed(self):
    latch = DriverSteerTorqueLatch()
    for _ in range(DriverSteerTorqueLatch.ENTER_FRAMES - 1):
      self.assertFalse(latch.update(30.0, True))
    self.assertTrue(latch.update(30.0, True))

  def test_exit_clears_after_low_torque_hold(self):
    latch = DriverSteerTorqueLatch()
    for _ in range(DriverSteerTorqueLatch.ENTER_FRAMES):
      latch.update(30.0, True)
    for _ in range(DriverSteerTorqueLatch.EXIT_FRAMES - 1):
      self.assertTrue(latch.update(2.0, True))
    self.assertFalse(latch.update(2.0, True))

  def test_disabled_resets_state(self):
    latch = DriverSteerTorqueLatch()
    for _ in range(DriverSteerTorqueLatch.ENTER_FRAMES):
      latch.update(30.0, True)
    self.assertFalse(latch.update(30.0, False))
    self.assertFalse(latch.update(30.0, True))


if __name__ == "__main__":
  unittest.main()