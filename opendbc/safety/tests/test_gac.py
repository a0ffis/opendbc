#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py


LKAS_CMD = 0x17C


class TestGacSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "gac_aion_ut"
  SAFETY_MODEL = CarParams.SafetyModel.gac

  RELAY_MALFUNCTION_ADDRS = {0: (LKAS_CMD,)}
  FWD_BLACKLISTED_ADDRS = {2: [LKAS_CMD]}
  TX_MSGS = [[LKAS_CMD, 0]]

  MAIN_BUS = 0
  CAM_BUS = 2

  STEER_ANGLE_MAX = 530
  STEER_ANGLE_TEST_MAX = 775  # the CAN field holds at most +780 deg
  DEG_TO_CAN = 10

  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, .2]
  ANGLE_RATE_DOWN = [5., 2., .3]

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"STEER_ANGLE_CMD": angle, "LKAS_STATE": 0x80 if enabled else 0x40}
    return self.packer.make_can_msg_safety("LKAS_CMD", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    values = {"STEER_ANGLE": angle}
    return self.packer.make_can_msg_safety("EPS_STEERING", self.MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"LKAS_FLAGS_ACC_ENGAGED": enable}
    return self.packer.make_can_msg_safety("LKAS_CMD", self.CAM_BUS, values)

  def _speed_msg(self, speed):
    kph = speed * 3.6
    values = {"WHEEL_SPEED_FL": kph, "WHEEL_SPEED_FR": kph, "WHEEL_SPEED_RL": kph, "WHEEL_SPEED_RR": kph}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("BRAKE_STATUS", self.MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": int(gas * 100)}
    return self.packer.make_can_msg_safety("PEDALS", self.MAIN_BUS, values)

  def test_rx_checksum(self):
    # a frame with a wrong CRC must not be read
    msg = self._user_brake_msg(True)
    self.assertTrue(self._rx(msg))
    bad = self._user_brake_msg(True)
    bad[0].data[0] ^= 0xFF
    self.assertFalse(self._rx(bad))


class TestGacIgnition(common.SafetyTestBase):
  # ignition is on while EPS_STEERING (0x16B) frames arrive with a valid CRC and a following counter;
  # the firmware turns it off after 2 s without them
  DBC = "gac_aion_ut"
  SAFETY_MODEL = None

  def _msg(self, counter, bus=0):
    return self.packer.make_can_msg_safety("EPS_STEERING", bus, {"COUNTER": counter % 256})

  def _ignition_after(self, msg):
    self.safety.ignition_can_cnt = 1234
    self.safety.ignition_can_hook(msg)
    return self.safety.get_ignition_can(), self.safety.ignition_can_cnt

  def test_on_and_counter_wrap(self):
    self.assertEqual(self._ignition_after(self._msg(0)), (False, 1234))  # first frame has no counter to follow
    for c in range(1, 300):
      self.assertEqual(self._ignition_after(self._msg(c)), (True, 0))

  def test_counter_skip_ignored(self):
    self._ignition_after(self._msg(5))
    self.assertEqual(self._ignition_after(self._msg(7)), (False, 1234))

  def test_bad_checksum_ignored(self):
    self._ignition_after(self._msg(5))
    msg = self._msg(6)
    msg[0].data[0] ^= 0xFF
    self.assertEqual(self._ignition_after(msg), (False, 1234))

  def test_wrong_bus_or_length_ignored(self):
    for c in range(3):
      self.assertEqual(self._ignition_after(self._msg(c, bus=2)), (False, 1234))
    short = [libsafety_py.make_CANPacket(0x16B, 0, bytes(self._msg(c)[0].data[0:48])) for c in range(3)]
    for msg in short:
      self.assertEqual(self._ignition_after(msg), (False, 1234))


if __name__ == "__main__":
  unittest.main()
