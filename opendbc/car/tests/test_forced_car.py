import unittest

from opendbc.car.forced_car import CAR_PLATFORMS, fingerprint_to_display_name, get_fixed_car, remove_year
from opendbc.car.values import PLATFORMS


class FakeParams:
  def __init__(self, car_name=None):
    self.values = {"CarName": car_name}
    self.removed = []

  def get(self, key):
    return self.values.get(key)

  def remove(self, key):
    self.removed.append(key)
    self.values.pop(key, None)


class TestForcedCar(unittest.TestCase):
  def test_car_platform_names_cover_every_registered_platform(self):
    self.assertEqual(set(PLATFORMS), CAR_PLATFORMS)

  def test_detected_name_uses_first_platform_documentation_name(self):
    fingerprint, platform = next(
      (fingerprint, platform) for fingerprint, platform in PLATFORMS.items()
      if any(getattr(doc, "name", None) for doc in platform.config.car_docs)
    )
    expected = next(doc.name for doc in platform.config.car_docs if getattr(doc, "name", None))
    self.assertEqual(expected, fingerprint_to_display_name(fingerprint))

  def test_fingerprint_name_falls_back_to_readable_identifier(self):
    self.assertEqual("Unknown Model", fingerprint_to_display_name("UNKNOWN_MODEL"))

  def test_remove_year_strips_only_a_valid_trailing_year(self):
    self.assertEqual("Example Model", remove_year("Example Model 2020-2024"))
    self.assertEqual("Example Model", remove_year("Example Model 24"))
    self.assertEqual("Example Model 1200", remove_year("Example Model 1200"))
    self.assertIsNone(remove_year(None))

  def test_fixed_car_returns_platform_and_original_name(self):
    name = next(
      doc.name for platform in PLATFORMS.values() for doc in platform.config.car_docs if getattr(doc, "name", None)
    )
    params = FakeParams(name)
    fingerprint, car_name = get_fixed_car(params)
    self.assertIsNotNone(fingerprint)
    self.assertEqual(name, car_name)
    self.assertEqual([], params.removed)

  def test_invalid_fixed_car_name_is_cleared(self):
    params = FakeParams("Definitely Not A Supported Vehicle 2099")
    self.assertEqual((None, None), get_fixed_car(params))
    self.assertIsNone(params.get("CarName"))
    self.assertEqual(["CarName"], params.removed)


if __name__ == "__main__":
  unittest.main()
