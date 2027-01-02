import unittest
from unittest.mock import patch

from opendbc.car.byd.radar_interface import (
  RadarInterface,
  SEAL6_PUBLISH_DEFAULT,
  SEAL6_PUBLISH_LOW_SPEED_CLOSE,
  SEAL6_RADAR_TIMEOUT_NS,
)
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.byd.values import CANBUS, CAR, DBC
from opendbc.car.structs import CarParams


def new_radar():
  return RadarInterface(CarParams.new_message(carFingerprint=CAR.BYD_SEAL6, wheelSpeedFactor=1.0))


def scan(radar, frame, payload, index=0, time_ns=None, extra_frames=None):
  time_ns = time_ns if time_ns is not None else 1_000_000_000 + frame * 50_000_000
  frames = [(0x670 + i, (payload if i == index else 0).to_bytes(64, "little"), 1) for i in range(16)]
  if extra_frames:
    frames.extend(extra_frames)
  return radar.update([(time_ns, frames)])


def set_highway_speed(radar, time_ns, kph=20):
  packer = CANPacker(DBC[CAR.BYD_SEAL6][Bus.pt])
  wheel = packer.make_can_msg(
    "WHEEL_SPEED", CANBUS.main_bus, {f"WHEELSPEED_{k}": kph for k in ("FL", "FR", "BL", "BR")},
  )
  radar.speed_cp.update([(time_ns, [wheel])])


class TestSeal6RadarInterface(unittest.TestCase):
  def test_both_records_confirm_and_missing_frames_clear_tracks(self):
    radar = new_radar()
    payload = (160 << 50) | (964 << 64) | (992 << 96) | (192 << 186) | (30 << 200)
    for i in range(SEAL6_PUBLISH_DEFAULT):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, payload | (1 << 309))
      assert len(out.points) == (i == SEAL6_PUBLISH_DEFAULT - 1)
    assert abs(out.points[0].dRel - 10.375) < 1e-6
    assert abs(out.points[0].yRel - (-0.6)) < 1e-6
    assert abs(out.points[0].vRel - (-1.0)) < 1e-6
    for i in range(SEAL6_PUBLISH_DEFAULT, SEAL6_PUBLISH_DEFAULT * 2):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, payload | (1 << 371))
      assert len(out.points) == (i == SEAL6_PUBLISH_DEFAULT * 2 - 1)
    assert abs(out.points[0].dRel - 12.375) < 1e-6
    assert abs(out.points[0].yRel - 0.3) < 1e-6
    assert not scan(radar, SEAL6_PUBLISH_DEFAULT + 3, 0, index=1).points

  def test_stale_scan_publishes_error_once(self):
    radar = new_radar()
    for i in range(SEAL6_PUBLISH_DEFAULT):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, (160 << 50) | (1 << 309))
    assert out.points
    with patch("opendbc.car.byd.radar_interface.time.monotonic_ns", return_value=radar.last_wall + SEAL6_RADAR_TIMEOUT_NS + 1):
      out = radar.update([])
      assert not out.points and out.errors.canError
      assert radar.update([]) is None

  def test_recycled_slot_uses_new_track_id(self):
    radar = new_radar()
    for i in range(SEAL6_PUBLISH_DEFAULT):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, (160 << 50) | (1 << 309))
    track_id = out.points[0].trackId
    out = scan(radar, SEAL6_PUBLISH_DEFAULT, (480 << 50) | (1 << 309))
    assert out.points[0].trackId != track_id

  def test_track_id_is_reused_when_object_changes_slot(self):
    radar = new_radar()
    payload = (160 << 50) | (1 << 309)
    for i in range(SEAL6_PUBLISH_DEFAULT):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, payload)
    track_id = out.points[0].trackId
    for i in range(SEAL6_PUBLISH_DEFAULT, SEAL6_PUBLISH_DEFAULT * 2):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, payload, index=1)
    assert out.points[0].trackId == track_id

  def test_low_speed_side_return_rejected_after_center_confirmation(self):
    radar = new_radar()
    packer = CANPacker(DBC[CAR.BYD_SEAL6][Bus.pt])
    wheel = packer.make_can_msg("WHEEL_SPEED", CANBUS.main_bus,
                                {f"WHEELSPEED_{k}": 8 for k in ("FL", "FR", "BL", "BR")})
    payload = (240 << 50) | (64 << 186) | (46 << 200) | (1 << 309) | (1 << 371)
    for i in range(SEAL6_PUBLISH_LOW_SPEED_CLOSE):
      radar.speed_cp.update([(1_000_000_000 + i * 50_000_000, [wheel])])
      out = scan(radar, i, payload, time_ns=1_000_000_000 + i * 50_000_000)
    # Side-vs-center cleanup runs in the same scan as publish; only center remains.
    assert len(out.points) == 1
    assert abs(out.points[0].dRel - 15.375) < 1e-6

  def test_replay_clock_ignores_wall_time_and_clears_on_rewind(self):
    radar = new_radar()
    for i in range(SEAL6_PUBLISH_DEFAULT):
      set_highway_speed(radar, 1_000_000_000 + i * 50_000_000)
      out = scan(radar, i, (160 << 50) | (1 << 309))
    assert out.points
    with patch("opendbc.car.byd.radar_interface.time.monotonic_ns", return_value=radar.last_wall + 10 * SEAL6_RADAR_TIMEOUT_NS):
      out = radar.update([(1_150_000_000, [(0x67f, bytes(64), 1)])])
      assert out is None or not out.points
      out = radar.update([(1_000_000_000, [(0x67f, bytes(64), 1)])])
    assert out is not None and not out.points

  def test_low_speed_range_snap_is_rejected(self):
    radar = new_radar()
    radar.seal6_prev_drel[0] = 12.0
    self.assertTrue(radar._seal6_low_speed_snap_untrusted(14.0, 0.1, 0.0, 2.0, 12.0))
    self.assertFalse(radar._seal6_low_speed_snap_untrusted(12.5, 0.1, 0.0, 2.0, 12.0))


if __name__ == "__main__":
  unittest.main()