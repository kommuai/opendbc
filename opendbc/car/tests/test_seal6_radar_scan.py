import unittest

from opendbc.car.byd.radar_interface import RadarInterface
from opendbc.car.byd.values import CAR
from opendbc.car.structs import CarParams


class TestSeal6RadarScan(unittest.TestCase):
  def test_seal6_can_scan_publishes_only_valid_records(self):
    cp = CarParams.new_message(carFingerprint=CAR.BYD_SEAL6, wheelSpeedFactor=1.0)
    empty = bytes(64)
    # Wire values: 10 m and 12 m, with lateral offsets of -0.30 m and +0.20 m.
    records = (160 << 50) | (994 << 64) | (992 << 96) | (192 << 186) | (20 << 200) | (16 << 232)
    valid_1, valid_2 = 1 << 309, 1 << 371

    def scan(radar, target, frame, validity):
      payload = (records | validity).to_bytes(64, "little")
      frames = [(address, payload if address == target else empty, 1) for address in range(0x670, 0x680)]
      return radar.update([(1_000_000_000 + frame * 50_000_000, frames)])

    for target in range(0x670, 0x680):
      with self.subTest(address=hex(target)):
        radar = RadarInterface(cp)

        for frame in range(10):
          result = scan(radar, target, frame, valid_1 | valid_2)

        self.assertFalse(result.errors.canError)
        points = sorted(result.points, key=lambda pt: pt.dRel)
        self.assertEqual(len(points), 2)
        self.assertNotEqual(points[0].trackId, points[1].trackId)
        for point, expected in zip(points, ((10.375, -0.30, -1.0), (12.375, 0.20, 0.5)), strict=True):
          self.assertAlmostEqual(point.dRel, expected[0])
          self.assertAlmostEqual(point.yRel, expected[1])
          self.assertAlmostEqual(point.vRel, expected[2])

        result = scan(radar, target, 10, valid_2)
        self.assertEqual([pt.trackId for pt in result.points], [points[1].trackId])
        self.assertEqual(len(scan(radar, target, 11, 0).points), 0)
