#!/usr/bin/env python3
from collections import defaultdict
import unittest
from types import SimpleNamespace

from opendbc.can import CANDefine
from opendbc.car import Bus
from opendbc.car.byd_legacy.carstate import CarState
from opendbc.car.byd_legacy.values import (
  BYD_DISTANCE_TO_PERSONALITY,
  BydLegacyFlags,
  CAR,
  DBC,
  step_byd_distance_personality,
  update_byd_distance_personality,
)


def make_parser():
  return SimpleNamespace(
    vl=defaultdict(lambda: defaultdict(float)),
    ts_nanos=defaultdict(lambda: defaultdict(int)),
  )


class RecordingParams:
  def __init__(self):
    self.writes: list[tuple[str, int]] = []

  def put(self, key: str, dat: int, block: bool = False) -> None:
    self.writes.append((key, dat))


class TestBydLegacyDistancePersonality(unittest.TestCase):
  def test_song_plus_dbc_distance_values_share_the_same_bar_encoding(self):
    expected = {1: "1BAR", 2: "2BAR", 3: "3BAR", 4: "4BAR"}
    dbc = DBC[CAR.BYD_SONG_PLUS_DMI_21][Bus.pt]
    message = CANDefine(dbc).dv["ACC_HUD_ADAS"]
    self.assertEqual(expected, message["SetDistance"])
    disengage = [value for value, label in message["Notify"].items() if label == "DISENGAGE"]
    self.assertEqual([8], disengage)

  def test_song_plus_carstate_parses_the_distance_signal(self):
    cp = SimpleNamespace(carFingerprint=CAR.BYD_SONG_PLUS_DMI_21, flags=BydLegacyFlags.ACC_ON_ESC)
    parsers = CarState.get_can_parsers(cp)
    self.assertIn("ACC_HUD_ADAS", [state.name for state in parsers[Bus.pt].message_states.values()])

  def test_song_plus_uses_the_same_personality_mapping(self):
    expected = {1: 0, 2: 1, 3: 2, 4: 2}
    cp = SimpleNamespace(carFingerprint=CAR.BYD_SONG_PLUS_DMI_21, flags=BydLegacyFlags.ACC_ON_ESC, wheelSpeedFactor=1)
    pt = make_parser()
    cam = make_parser()
    cs = CarState(cp)
    cs.params = params = RecordingParams()
    parsers = {Bus.pt: pt, Bus.cam: cam}
    hud = pt.vl["ACC_HUD_ADAS"]

    hud["Notify"] = 0
    for distance, personality in expected.items():
      hud["SetDistance"] = distance
      cs.update(parsers)
      self.assertEqual(("LongitudinalPersonality", personality), params.writes[-1])

  def test_every_bar_maps_to_the_same_absolute_personality(self):
    params = RecordingParams()

    for prev_distance, distance, expected in (
      (1, 2, 1),
      (2, 3, 2),
      (3, 4, 2),
      (4, 3, 2),
      (3, 2, 1),
      (2, 1, 0),
    ):
      self.assertTrue(update_byd_distance_personality(params, prev_distance, distance, 0))
      self.assertEqual(("LongitudinalPersonality", expected), params.writes[-1])

    self.assertEqual({1: 0, 2: 1, 3: 2, 4: 2}, BYD_DISTANCE_TO_PERSONALITY)

  def test_song_plus_button_edges_use_the_shared_mapping(self):
    cp = SimpleNamespace(carFingerprint=CAR.BYD_SONG_PLUS_DMI_21, flags=BydLegacyFlags.ACC_ON_ESC, wheelSpeedFactor=1)
    pt = make_parser()
    cam = make_parser()
    cs = CarState(cp)
    cs.params = params = RecordingParams()
    parsers = {Bus.pt: pt, Bus.cam: cam}
    hud = pt.vl["ACC_HUD_ADAS"]
    buttons = pt.vl["PCM_BUTTONS"]

    hud["SetDistance"] = 1
    hud["Notify"] = 0
    cs.update(parsers)
    hud["SetDistance"] = 0
    hud["Notify"] = 8
    cs.update(parsers)
    buttons["BTN_AccDistanceIncrease"] = 1
    cs.update(parsers)
    self.assertEqual(("LongitudinalPersonality", 1), params.writes[-1])
    buttons["BTN_AccDistanceIncrease"] = 0
    cs.update(parsers)
    buttons["BTN_AccDistanceIncrease"] = 1
    cs.update(parsers)
    self.assertEqual(("LongitudinalPersonality", 2), params.writes[-1])

  def test_button_step_clamps_to_supported_bars(self):
    params = RecordingParams()
    distance, changed = step_byd_distance_personality(params, 1, -1)
    self.assertEqual((1, False), (distance, changed))
    distance, changed = step_byd_distance_personality(params, 4, 1)
    self.assertEqual((4, False), (distance, changed))
    distance, changed = step_byd_distance_personality(params, 3, -1)
    self.assertEqual((2, True), (distance, changed))
    self.assertEqual(("LongitudinalPersonality", 1), params.writes[-1])


if __name__ == "__main__":
  unittest.main()
