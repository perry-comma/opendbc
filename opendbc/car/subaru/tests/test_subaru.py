import unittest

from opendbc.car.structs import CarParams
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, SubaruFlags, SubaruSafetyFlags


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruAngleLKAS(unittest.TestCase):
  def test_angle_lkas_params(self):
    for platform in CAR:
      with self.subTest(platform=platform):
        CP = CarInterface.get_non_essential_params(platform)
        angle = bool(CP.flags & SubaruFlags.LKAS_ANGLE)
        self.assertEqual(angle, CP.steerControlType == CarParams.SteerControlType.angle)
        self.assertEqual(angle, bool(CP.safetyConfigs[0].safetyParam & SubaruSafetyFlags.LKAS_ANGLE))
        # panda release builds only allow gen1 angle LKAS, gen2 angle cars must stay dashcam
        if angle and CP.flags & SubaruFlags.GLOBAL_GEN2:
          self.assertTrue(CP.dashcamOnly)

    self.assertFalse(CarInterface.get_non_essential_params(CAR.SUBARU_FORESTER_2022).dashcamOnly)


if __name__ == "__main__":
  unittest.main()
