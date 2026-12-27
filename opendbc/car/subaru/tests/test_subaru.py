import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruAngleControl(unittest.TestCase):
  def setUp(self):
    self.CI = CarInterface(CarInterface.get_non_essential_params(CAR.SUBARU_CROSSTREK_2025))
    self.CI.update([])

  def test_steer_request(self):
    max_angle = get_max_angle_vm(25 - 1, VehicleModel(get_safety_CP()), CarControllerParams(self.CI.CP))
    for i, (v_ego, angle, lat_active, steer_req) in enumerate((
      (25, 0, True, False),  # one inactive message first
      (25, 0, True, True),
      (25, 0, False, False),
      (25, -max_angle - 1, True, False),  # don't start past the lateral accel limit
      (25, max_angle - 1, True, False),
      (25, max_angle - 1, True, True),
      (25, max_angle + 1, True, True),  # keep steering once active
      (35, 0, True, True),
      (35, 0, True, False),  # let go when the speed jumps, panda would block us
      (2, 189, True, True),
      (2, 191, True, True),
      (2, -196, True, False),  # release past the max angle
      (2, 189, True, True),
    )):
      self.CI.CS.out.vEgoRaw = v_ego
      self.CI.CS.out.steeringAngleDeg = angle
      CC = structs.CarControl(latActive=lat_active).as_reader()
      can_sends = self.CI.apply(CC)[1] + self.CI.apply(CC)[1]  # one steering message every two frames
      dat, = [dat for addr, dat, _ in can_sends if addr == 0x124]
      self.assertEqual(steer_req, bool(dat[1] & 0x10), f"message {i}")

  def test_cancel_cruise(self):
    # EyeSight gets the car's message, only the seatbelt and checksum change to cancel
    stock, unbuckled = bytes.fromhex("c10a118782fa1000"), bytes.fromhex("c20a118782fa1100")
    self.CI.update([(0, [CanData(0x390, stock, 0)] * 2)])
    for cancel, brake, dat in ((False, False, stock), (True, False, unbuckled), (True, True, stock)):
      self.CI.CS.out.brakePressed = brake
      CC = structs.CarControl(cruiseControl=structs.CarControl.CruiseControl(cancel=cancel)).as_reader()
      self.assertEqual([(0x390, dat, 2)] * 2, [msg for msg in self.CI.apply(CC)[1] if msg[0] in (0x221, 0x390)])

    # nothing to forward
    self.CI.update([])
    self.assertFalse(any(msg[0] == 0x390 for msg in self.CI.apply(CC)[1]))
