#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

DTQ_RQ1 = 0x0E1


class TestMercedesSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):

  DBC = "mercedes_w166"
  SAFETY_MODEL = CarParams.SafetyModel.mercedes

  TX_MSGS = [[DTQ_RQ1, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (DTQ_RQ1,)}
  FWD_BLACKLISTED_ADDRS = {2: [DTQ_RQ1]}

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 20
  MAX_TORQUE_LOOKUP = [0], [1000]
  MAX_RT_DELTA = 188

  DRIVER_TORQUE_ALLOWANCE = 100
  DRIVER_TORQUE_FACTOR = 4

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"DTQ_AddRf_Rq": torque, "DTQ_RfIfc_Rq": steer_req, "DTQ_Stat_RDU": 3 if steer_req else 2}
    return self.packer.make_can_msg_safety("DTQ_Rq1", 0, values)

  def _speed_msg(self, speed):
    # vehicle_moving only: wheel rpm, any nonzero wheel
    rpm = speed * 60 / 2.25
    values = {f"WhlRPM_{w}": rpm for w in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHL_STAT2", 0, values)

  def _speed_msg_2(self, speed):
    return None

  def _torque_driver_msg(self, torque):
    values = {"StW_Trq_EPS": torque * 0.01}
    return self.packer.make_can_msg_safety("STA_RS", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrkPdl_Stat": 1 if brake else 0}
    return self.packer.make_can_msg_safety("BRK_STAT", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AccelPdlPosn": gas * 0.4}
    return self.packer.make_can_msg_safety("ENG_RS3", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"LDC_DTR_Stat": 1 if enable else 5}
    return self.packer.make_can_msg_safety("LDC_DISP_RQ", 0, values)

  def test_cruise_states(self):
    # only DTR_ON (DISTRONIC actively controlling) allows controls
    for state in range(16):
      self._rx(self._pcm_status_msg(False))
      self._rx(self.packer.make_can_msg_safety("LDC_DISP_RQ", 0, {"LDC_DTR_Stat": state}))
      self.assertEqual(state == 1, self.safety.get_controls_allowed(), state)

  def test_brake_pedal_states(self):
    # UPSTOP, PSD, NDEF2, SNA: only PSD is pressed
    for state in range(4):
      self._rx(self.packer.make_can_msg_safety("BRK_STAT", 0, {"BrkPdl_Stat": state}))
      self.assertEqual(state == 1, self.safety.get_brake_pressed_prev(), state)

  def test_angle_interface_blocked(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for angl_ifc in (0, 1):
        msg = self.packer.make_can_msg_safety("DTQ_Rq1", 0, {"DTQ_Stat_RDU": 2, "DTQ_AnglIfc_Rq": angl_ifc})
        self.assertEqual(angl_ifc == 0, self._tx(msg))

  def test_steer_state_matches_request(self):
    self.safety.set_controls_allowed(True)
    for state in range(16):
      for steer_req in (0, 1):
        msg = self.packer.make_can_msg_safety("DTQ_Rq1", 0, {"DTQ_Stat_RDU": state, "DTQ_RfIfc_Rq": steer_req})
        self.assertEqual((state == 3) == bool(steer_req), self._tx(msg), (state, steer_req))

  def test_legacy_checksum_known_answer(self):
    # W204 public capture (analysis/public_can/canbiz_w204_captures): ENG_RS3 02 42 7D 00 00 93 A3 5B
    # byte 7 is CRC-8/SAE-J1850 over bytes 0-6 and byte 6 high nibble is the counter
    dat = bytes.fromhex("02427d000093a35b")
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x105, 0, dat)))
    bad = dat[:7] + bytes([dat[7] ^ 0x01])
    self.assertFalse(self._rx(libsafety_py.make_CANPacket(0x105, 0, bad)))


if __name__ == "__main__":
  unittest.main()
