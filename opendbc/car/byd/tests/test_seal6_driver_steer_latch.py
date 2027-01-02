#!/usr/bin/env python3
"""Simulate Seal6 driver torque latch vs legacy carcontroller override logic."""
import unittest

from opendbc.car.byd.driver_steer_latch import DriverSteerTorqueLatch, DriverSteerTorqueLatchParams

ENTER_NM = 25
EXIT_NM = 4
ENTER_FRAMES = 5
EXIT_FRAMES = 20
DISENGAGE_HOLD_FRAMES = 100

PARAMS = DriverSteerTorqueLatchParams(
  ENTER_NM, EXIT_NM, ENTER_FRAMES, EXIT_FRAMES, DISENGAGE_HOLD_FRAMES,
)


class LegacySeal6Latch:
  """Copy of pre-refactor carcontroller latch for equivalence checks."""

  def __init__(self):
    self.active = False
    self.enter_count = 0
    self.exit_count = 0

  def update(self, driver_torque: float, lat_active: bool) -> bool:
    if not lat_active:
      self.active = False
      self.enter_count = 0
      self.exit_count = 0
      return False
    if self.active:
      if driver_torque <= EXIT_NM:
        self.exit_count += 1
        if self.exit_count >= EXIT_FRAMES:
          self.active = False
          self.enter_count = 0
          self.exit_count = 0
      else:
        self.exit_count = 0
    elif driver_torque >= ENTER_NM:
      self.enter_count += 1
      if self.enter_count >= ENTER_FRAMES:
        self.active = True
        self.enter_count = 0
        self.exit_count = 0
    else:
      self.enter_count = 0
    return self.active


def run_trace(torques: list[float], lat_active: list[bool], latch: DriverSteerTorqueLatch):
  pressed_hist = []
  disengage_hist = []
  steer_req_hist = []
  for t_nm, lat in zip(torques, lat_active, strict=True):
    pressed, dis = latch.update(t_nm, lat)
    pressed_hist.append(pressed)
    disengage_hist.append(dis)
    steer_req_hist.append(lat and not pressed)
  return pressed_hist, disengage_hist, steer_req_hist


class TestSeal6DriverSteerLatchSim(unittest.TestCase):
  def test_matches_legacy_latch_on_recorded_scenarios(self):
    scenarios = {
      "lka_glitch_spikes": [7.6] * 10 + [0.0] * 5,
      "firm_enter": [0.0] * 3 + [26.0] * 10 + [15.0] * 30,
      "enter_exit_hysteresis": (
        [0.0] * 2 + [30.0] * 8 + [3.0] * 25 + [0.0] * 10
      ),
      "brief_spike_no_latch": [0.0] * 2 + [28.0] * 3 + [0.0] * 20,
    }
    lat = [True] * 200
    for name, base in scenarios.items():
      torques = (base * 5)[:80]
      leg = []
      mod_pressed = []
      latch = DriverSteerTorqueLatch(PARAMS)
      leg_obj = LegacySeal6Latch()
      for t_nm in torques:
        leg.append(leg_obj.update(t_nm, True))
        p, _ = latch.update(t_nm, True)
        mod_pressed.append(p)
      with self.subTest(scenario=name):
        self.assertEqual(leg, mod_pressed)

  def test_lka_noise_below_enter_never_requests_steer_after_transient(self):
    latch = DriverSteerTorqueLatch(PARAMS)
    torques = [7.6, 8.0, 6.5, 7.0] * 20
    pressed, _, steer_req = run_trace(torques, [True] * len(torques), latch)
    self.assertFalse(any(pressed))
    self.assertTrue(all(steer_req))

  def test_steer_req_drops_when_pressed_latched(self):
    latch = DriverSteerTorqueLatch(PARAMS)
    torques = [0.0] * 4 + [30.0] * 40
    _, _, steer_req = run_trace(torques, [True] * len(torques), latch)
    self.assertFalse(steer_req[8])
    self.assertTrue(steer_req[0])

  def test_hard_disengage_fires_once_after_sustained_torque(self):
    latch = DriverSteerTorqueLatch(PARAMS)
    torques = [0.0] * 4 + [30.0] * 150
    _, disengage, _ = run_trace(torques, [True] * len(torques), latch)
    self.assertEqual(sum(disengage), 1)
    self.assertGreater(disengage.index(True), ENTER_FRAMES)


if __name__ == "__main__":
  unittest.main()