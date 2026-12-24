"""Contract of the generic steering observer with OpenDBC, independent of CAN layout.

The observer compares controlsState curvature with calibrated yaw. Only common
CarState/CarControl fields cross this boundary. Native torque is diagnostic and
must not be interpreted as a universally calibrated force.
"""
import math
import unittest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces


class TestSteeringObservation(unittest.TestCase):
  def test_platform_metadata(self):
    modes = set()
    for name, interface in interfaces.items():
      with self.subTest(platform=name):
        cp = interface.get_non_essential_params(name)
        if cp.notCar:
          continue
        with structs.CarParams.from_bytes(cp.to_bytes()) as restored:
          mode = str(restored.steerControlType)
          modes.add(mode)
          self.assertIn(mode, ("angle", "torque", "curvature"))
          self.assertTrue(restored.carFingerprint)
          for value in (restored.wheelbase, restored.steerRatio):
            self.assertTrue(math.isfinite(value) and value > 0)
          # A zero nominal delay is possible. Require a separate measured delay at runtime.
          self.assertTrue(math.isfinite(restored.steerActuatorDelay) and restored.steerActuatorDelay >= 0)
    self.assertEqual(modes, {"angle", "torque", "curvature"})

  def test_state_boundary(self):
    cs = structs.CarState.new_message(canValid=True, vEgo=17., steeringAngleDeg=-2., steeringRateDeg=3., steeringTorque=-12.)
    for field in ("steerFaultTemporary", "steerFaultPermanent", "steeringPressed", "steeringDisengage",
                  "leftBlinker", "rightBlinker", "standstill", "canTimeout"):
      with self.subTest(field=field):
        setattr(cs, field, True)
        with structs.CarState.from_bytes(cs.to_bytes()) as state:
          self.assertTrue(getattr(state, field))
          self.assertTrue(state.canValid)
          self.assertEqual((state.vEgo, state.steeringAngleDeg, state.steeringRateDeg, state.steeringTorque), (17., -2., 3., -12.))
        setattr(cs, field, False)
        cs.clear_write_flag()
    cc = structs.CarControl.new_message(enabled=True, latActive=False)
    with structs.CarControl.from_bytes(cc.to_bytes()) as control:
      self.assertFalse(control.latActive)
