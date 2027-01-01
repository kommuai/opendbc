import unittest
from unittest.mock import patch

from opendbc.car.byd.radar_interface import RadarInterface, SEAL6_RADAR_TIMEOUT_NS
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.byd.values import CANBUS, CAR, DBC
from opendbc.car.structs import CarParams


def new_radar():
  return RadarInterface(CarParams.new_message(carFingerprint=CAR.BYD_SEAL6, wheelSpeedFactor=1.0))


def scan(radar, frame, payload, index=0):
  time_ns = 1_000_000_000 + frame * 50_000_000
  frames = [(0x670 + i, (payload if i == index else 0).to_bytes(64, "little"), 1) for i in range(16)]
  return radar.update([(time_ns, frames)])


class TestSeal6RadarInterface(unittest.TestCase):
  def test_both_records_confirm_and_missing_frames_clear_tracks(self):
    radar = new_radar()
    payload = (160 << 50) | (964 << 64) | (992 << 96) | (192 << 186) | (30 << 200)
    # Supply wheel speed above the standstill gate for the first return.
    packer = CANPacker(DBC[CAR.BYD_SEAL6][Bus.pt])
    wheel = packer.make_can_msg("WHEEL_SPEED", CANBUS.main_bus,
                                {f"WHEELSPEED_{k}": 20 for k in ("FL", "FR", "BL", "BR")})
    radar.speed_cp.update([(1_000_000_000, [wheel])])
    for i in range(3):
      out = scan(radar, i, payload | (1 << 309))
      assert len(out.points) == (i == 2)
    assert abs(out.points[0].dRel - 10.375) < 1e-6
    assert abs(out.points[0].yRel - (-0.6)) < 1e-6
    assert abs(out.points[0].vRel - (-1.0)) < 1e-6
    for i in range(3, 6):
      out = scan(radar, i, payload | (1 << 371))
      assert len(out.points) == (i == 5)
    assert abs(out.points[0].dRel - 12.375) < 1e-6
    assert abs(out.points[0].yRel - 0.3) < 1e-6
    assert not scan(radar, 6, 0, index=1).points


  def test_stale_scan_publishes_error_once(self):
    radar = new_radar()
    for i in range(3):
      out = scan(radar, i, (160 << 50) | (1 << 309))
    assert out.points
    with patch("opendbc.car.byd.radar_interface.time.monotonic_ns", return_value=radar.last_wall + SEAL6_RADAR_TIMEOUT_NS + 1):
      out = radar.update([])
      assert not out.points and out.errors.canError
      assert radar.update([]) is None




  def test_recycled_slot_uses_new_track_id(self):
    radar = new_radar()
    for i in range(3):
      out = scan(radar, i, (160 << 50) | (1 << 309))
    track_id = out.points[0].trackId
    out = scan(radar, 3, (480 << 50) | (1 << 309))
    assert out.points[0].trackId != track_id


  def test_track_id_is_reused_when_object_changes_slot(self):
    radar = new_radar()
    payload = (160 << 50) | (1 << 309)
    for i in range(3):
      out = scan(radar, i, payload)
    track_id = out.points[0].trackId
    for i in range(3, 6):
      out = scan(radar, i, payload, index=1)
    assert out.points[0].trackId == track_id


  def test_low_speed_side_return_rejected_after_center_confirmation(self):
    radar = new_radar()
    # Two records from the same frame, at 15 m centered and 4 m off center.
    payload = (240 << 50) | (64 << 186) | (46 << 200) | (1 << 309) | (1 << 371)
    for i in range(10):
      out = scan(radar, i, payload)
      if i == 8:
        assert len(out.points) == 2
    assert len(out.points) == 1
    assert abs(out.points[0].dRel - 15.375) < 1e-6


  def test_replay_clock_ignores_wall_time_and_clears_on_rewind(self):
    radar = new_radar()
    for i in range(3):
      out = scan(radar, i, (160 << 50) | (1 << 309))
    assert out.points
    with patch("opendbc.car.byd.radar_interface.time.monotonic_ns", return_value=radar.last_wall + 10 * SEAL6_RADAR_TIMEOUT_NS):
      assert radar.update([(1_150_000_000, [(0x670, bytes(64), 1)])]) is None
      out = radar.update([(1_000_000_000, [(0x670, bytes(64), 1)])])
    assert not out.points and out.errors.canError


if __name__ == "__main__":
  unittest.main()
