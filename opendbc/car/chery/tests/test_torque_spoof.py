#!/usr/bin/env python3
import unittest

from opendbc.car.chery.cherycan import create_lkas_info_torque_spoof
from opendbc.car.chery.values import CAR, DBC
from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser


class TestCheryTorqueSpoof(unittest.TestCase):
  def test_mirrored_lkas_info_shares_contiguous_counter(self):
    dbc = DBC[CAR.CHERY_JETOUR_T1_IDM_PHEV]["pt"]
    packer = CANPacker(dbc)
    pt_parser = CANParser(dbc, [("LKAS_INFO", 0)], 0)
    cam_parser = CANParser(dbc, [("LKAS_INFO", 0)], 2)
    previous_counter = None

    for frame in range(18):
      messages = create_lkas_info_torque_spoof(
        packer, lkas_enable=False, spoof_active=False, inject_on_cam=True,
      )
      self.assertEqual([0, 2], [msg[2] for msg in messages])
      self.assertEqual(messages[0][1], messages[1][1])

      pt_parser.update([(frame, [messages[0]])])
      cam_parser.update([(frame, [messages[1]])])
      pt_counter = int(pt_parser.vl["LKAS_INFO"]["COUNTER"])
      cam_counter = int(cam_parser.vl["LKAS_INFO"]["COUNTER"])

      self.assertEqual(pt_counter, cam_counter)
      if previous_counter is not None:
        self.assertEqual((previous_counter + 1) % 16, pt_counter)
      previous_counter = pt_counter


if __name__ == "__main__":
  unittest.main()
