import unittest

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.mercedes.fingerprints import FW_VERSIONS
from opendbc.car.mercedes.mercedescan import crc8_j1850, mercedes_checksum
from opendbc.car.mercedes.values import CAR, DBC, CarControllerParams, WMI, ModelLine, ModelYear, match_fw_to_car_fuzzy
from opendbc.safety.tests.libsafety import libsafety_py

GearShifter = structs.CarState.GearShifter


class TestMercedesChecksum(unittest.TestCase):
  def test_crc8_j1850_check_value(self):
    self.assertEqual(crc8_j1850(b"123456789"), 0x4B)

  def test_legacy_checksum(self):
    # public W204 capture, ENG_RS3 (0x105): byte 7 is the CRC over bytes 0-6
    dat = bytearray.fromhex("02427d000093a35b")
    self.assertEqual(mercedes_checksum(0x105, None, dat), dat[7])

  def test_signal_group_crc(self):
    # public W205 capture, 0x020 {Signal Group ID 2Bh}: CRC over the group bytes followed by the group ID
    self.assertEqual(crc8_j1850(bytes.fromhex("09400c") + bytes([0x2B])), 0x07)
    self.assertEqual(crc8_j1850(bytes.fromhex("0a400c") + bytes([0x2B])), 0xBD)

  def test_dtq_rq1_round_trip(self):
    # the packer writes the signal group CRC into byte 0, and the parser accepts it
    dbc = DBC[CAR.MERCEDES_GLE_W166][Bus.pt]
    packer = CANPacker(dbc)
    parser = CANParser(dbc, [("DTQ_Rq1", 50)], 0)
    for i in range(20):
      _, dat, _ = packer.make_can_msg("DTQ_Rq1", 0, {"DTQ_Stat_RDU": 3, "DTQ_AddRf_Rq": -100 + i, "DTQ_RfIfc_Rq": 1})
      self.assertEqual(dat[0], crc8_j1850(dat[1:8] + bytes([0x27])))
      self.assertEqual(dat[1] & 0xF, i % 16)
      parser.update([(int(i * 2e7), [CanData(0xE1, dat, 0)])])
    self.assertTrue(parser.can_valid)
    self.assertEqual(parser.vl["DTQ_Rq1"]["DTQ_AddRf_Rq"], -81)


class TestMercedesFingerprint(unittest.TestCase):
  def test_vin_fuzzy_fingerprinting(self):
    for platform in CAR:
      for wmi in (*WMI, "WDC"):
        for line in (*ModelLine, "FB"):
          for year in (*ModelYear, "F", "L"):
            vin = f"{wmi}{line}5HB0{year}A000000"
            should_match = wmi in platform.config.wmis and line in platform.config.lines and year in platform.config.years
            matches = match_fw_to_car_fuzzy({}, vin, FW_VERSIONS)
            self.assertEqual(platform in matches, should_match, vin)
            self.assertLessEqual(len(matches), 1, vin)

  def test_real_vin_patterns(self):
    # model line / year patterns decoded with NHTSA vPIC
    self.assertEqual(match_fw_to_car_fuzzy({}, "4JGDA5HB0GA000000", FW_VERSIONS), {CAR.MERCEDES_GLE_W166})  # 2016 GLE350
    self.assertEqual(match_fw_to_car_fuzzy({}, "4JGED6EB0HA000000", FW_VERSIONS), {CAR.MERCEDES_GLE_W166})  # 2017 AMG GLE43 Coupe
    self.assertEqual(match_fw_to_car_fuzzy({}, "4JGDF6EE0GA000000", FW_VERSIONS), {CAR.MERCEDES_GLS_X166})  # 2016 GL450
    self.assertEqual(match_fw_to_car_fuzzy({}, "4JGDF7DE0KB000000", FW_VERSIONS), {CAR.MERCEDES_GLS_X166})  # 2019 GLS550
    self.assertEqual(match_fw_to_car_fuzzy({}, "4JGDA5JB0FA000000", FW_VERSIONS), set())  # 2015 ML350
    self.assertEqual(match_fw_to_car_fuzzy({}, "4JGFB4KB0LA000000", FW_VERSIONS), set())  # 2020 GLE350 (W167)


class TestMercedesCarState(unittest.TestCase):
  """Synthetic frames built from the DBC: checks carState wiring, not the car's real scaling"""

  def setUp(self):
    self.CarInterface = interfaces[CAR.MERCEDES_GLE_W166]
    self.CP = self.CarInterface.get_non_essential_params(CAR.MERCEDES_GLE_W166)
    self.CI = self.CarInterface(self.CP)
    self.packer = CANPacker(DBC[CAR.MERCEDES_GLE_W166][Bus.pt])

  def _frames(self, **kw):
    rpm = kw.get("speed", 0.) * 60 / 2.25
    msgs = [
      ("WHL_STAT2", 0, {f"WhlRPM_{w}": rpm for w in ("FL", "FR", "RL", "RR")}),
      ("STW_ANGL_STAT", 0, {"StW_Angl": kw.get("angle", 0.)}),
      ("STA_RS", 0, {"StW_Trq_EPS": kw.get("torque", 0.)}),
      ("ENG_RS3", 0, {"AccelPdlPosn": kw.get("gas", 0.)}),
      ("BRK_STAT", 0, {"BrkPdl_Stat": kw.get("brake", 0), "ESP_Md": 0}),
      ("EPKB_STAT", 0, {"PkBrk_Stat": 4}),
      ("SBW_RS_ISM", 0, {"TSL_Posn_ISM": kw.get("gear", 5)}),
      ("BODY_R1", 0, {f"DrRLtch_{d}_Stat": 1 for d in ("FL", "FR", "RL", "RR")} | {"DrRLtch_FL_Stat": kw.get("door", 1)}),
      ("ORC_A1", 0, {"Bckl_Sw_D_Stat": kw.get("belt", 0)}),
      ("TURN_IND", 0, {"TurnInd_Lt_On": kw.get("left", 0)}),
      ("STW_ACTN_RQ", 0, {"SpdCtrlLvr_Stat": kw.get("lever", 0)}),
      ("LDC_DISP_RQ", 0, {"LDC_DTR_Stat": kw.get("dtr", 1), "LDC_Spd_Dsr": kw.get("set_speed", 100), "LDC_SpdUnit_Rs": 0}),
      ("DTQ_Rs", 0, {"DTQ_Can_Stat": 0, "DTQ_Stat_EPS": 2}),
      ("EPS_STAT", 0, {"DTQ_Flt_Stat_EPS": 0}),
      ("DTQ_Rq1", 2, {"DTQ_Stat_RDU": 2}),
    ]
    return [CanData(*self.packer.make_can_msg(name, bus, values)) for name, bus, values in msgs]

  def _run(self, n=100, **kw):
    for _ in range(n):
      self._t = getattr(self, "_t", 0) + int(1e7)
      CS = self.CI.update([(self._t, self._frames(**kw))])
    return CS

  def test_carstate(self):
    CS = self._run(speed=20., angle=10., gear=5, set_speed=100)
    self.assertTrue(CS.canValid)
    self.assertAlmostEqual(CS.vEgoRaw, 20., delta=0.05)
    self.assertAlmostEqual(CS.steeringAngleDeg, -10.)
    self.assertEqual(CS.gearShifter, GearShifter.drive)
    self.assertTrue(CS.cruiseState.enabled)
    self.assertTrue(CS.cruiseState.available)
    self.assertAlmostEqual(CS.cruiseState.speed, 100 / 3.6, places=3)
    self.assertFalse(CS.gasPressed or CS.brakePressed or CS.doorOpen or CS.seatbeltUnlatched or CS.leftBlinker)
    self.assertFalse(CS.steerFaultTemporary or CS.steerFaultPermanent or CS.espDisabled or CS.parkingBrake)

    CS = self._run(gas=10., brake=1, gear=8, door=2, belt=1, left=1, dtr=5, torque=3.)
    self.assertTrue(CS.gasPressed and CS.brakePressed and CS.doorOpen and CS.seatbeltUnlatched and CS.leftBlinker)
    self.assertTrue(CS.steeringPressed)
    self.assertEqual(CS.gearShifter, GearShifter.park)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertTrue(CS.cruiseState.available)

  def test_cruise_lever_buttons(self):
    self._run(lever=0)
    CS = self.CI.update([(int(2e9), self._frames(lever=1))])
    self.assertEqual([(b.type, b.pressed) for b in CS.buttonEvents], [(structs.CarState.ButtonEvent.Type.cancel, True)])

  def test_controller_frames_pass_safety(self):
    # DTQ_Rq1 from the car controller, ramping to full request and back, must be accepted by the safety mode
    safety = libsafety_py.libsafety
    cfg = self.CP.safetyConfigs[-1]
    self.assertEqual(0, safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam))
    safety.init_tests()

    CS = self._run(speed=20.)
    for packet in self._frames(speed=20.):
      safety.safety_rx_hook(libsafety_py.make_CANPacket(packet.address, packet.src, packet.dat))
    safety.set_controls_allowed(True)

    sent = 0
    forces = []
    for i in range(600):
      CC = structs.CarControl()
      CC.latActive = 50 <= i < 550
      CC.actuators.torque = 1.0 if i < 300 else -1.0
      safety.set_timer(i * 10000)
      self.CI.CS.out = CS
      _, can_sends = self.CI.apply(CC.as_reader(), i * 10_000_000)
      for addr, dat, bus in can_sends:
        self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (i, dat.hex()))
        forces.append(self.CI.CC.apply_force_last)
        sent += 1
    self.assertEqual(sent, 300)
    self.assertEqual(max(forces), CarControllerParams.STEER_MAX)
    self.assertLess(min(forces), 0)

    # a frame above the limits is blocked
    _, dat, bus = self.packer.make_can_msg("DTQ_Rq1", 0, {"DTQ_Stat_RDU": 3, "DTQ_AddRf_Rq": 2000, "DTQ_RfIfc_Rq": 1})
    self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(0xE1, bus, dat)))


if __name__ == "__main__":
  unittest.main()
