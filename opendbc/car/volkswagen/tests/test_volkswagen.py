import random
import re
import unittest
from unittest.mock import call, patch

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.structs import CarParams
from opendbc.car.volkswagen import mebcan, pqcan
from opendbc.car.volkswagen.carcontroller import HCAMitigation
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, DBC, CarControllerParams as CCP, VolkswagenFlags, WMI, match_fw_to_car_fuzzy
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS
from opendbc.sunnypilot.car.volkswagen import mqbcan_ext

Ecu = CarParams.Ecu

CHASSIS_CODE_PATTERN = re.compile('[A-Z0-9]{2}')
# TODO: determine the unknown groups
SPARE_PART_FW_PATTERN = re.compile(b'\xf1\x87(?P<gateway>[0-9][0-9A-Z]{2})(?P<unknown>[0-9][0-9A-Z][0-9])(?P<unknown2>[0-9A-Z]{2}[0-9])([A-Z0-9]| )')


class TestVolkswagenHCAMitigation(unittest.TestCase):
  STUCK_TORQUE_FRAMES = round(CCP.STEER_TIME_STUCK_TORQUE / (DT_CTRL * CCP.STEER_STEP))

  def test_same_torque_mitigation(self):
    """Same-torque nudge fires at the threshold, in the correct direction, and resets cleanly."""
    hca_mitigation = HCAMitigation(CCP)

    for actuator_value in (-CCP.STEER_MAX, -1, 0, 1, CCP.STEER_MAX):
      hca_mitigation.update(0, 0)  # Reset mitigation state
      for frame in range(self.STUCK_TORQUE_FRAMES + 2):
        should_nudge = actuator_value != 0 and frame == self.STUCK_TORQUE_FRAMES
        expected_torque = actuator_value - (1, -1)[actuator_value < 0] if should_nudge else actuator_value
        assert hca_mitigation.update(actuator_value, actuator_value) == expected_torque, f"{frame=}"


class TestVolkswagenTorqueController(unittest.TestCase):
  def test_steering_and_emergency_assist_cadence(self):
    platform = CAR.VOLKSWAGEN_GOLF_MK7
    for stock_hca in (False, True):
      for lat_active in (False, True):
        for direction in (-1, 1):
          with self.subTest(stock_hca=stock_hca, lat_active=lat_active, direction=direction):
            fingerprint = {bus: {} for bus in range(4)}
            if stock_hca:
              fingerprint[2][0x126] = 8  # Stock HCA_01 enables Emergency Assist mitigation
            cp = CarInterface.get_params(platform, fingerprint, [], False, False, False)
            cp_sp = CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False)
            cp_ic = CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False)
            ci = CarInterface(cp, cp_sp, cp_ic)
            cc = structs.CarControl(latActive=lat_active)
            cc.actuators.torque = direction * 0.5
            cc = cc.as_reader()
            cc_sp, cc_ic = structs.CarControlSP(), structs.CarControlIC()
            eps_parser = CANParser(DBC[platform][Bus.pt], [("LH_EPS_03", 0)], ci.CC.CAN.cam)

            for frame in range(100):
              now_nanos = int(frame * DT_CTRL * 1e9)
              ci.update([])
              # Exercise both simulated torque and larger real driver input.
              ci.CS.out.steeringTorque = direction * (250 if frame >= 50 else 0)
              ci.CS.eps_stock_values["COUNTER"] = (frame // ci.CC.CCP.STEER_STEP) % 16
              actuators, sends = ci.apply(cc, cc_sp, cc_ic, now_nanos)
              steer_frame = frame % ci.CC.CCP.STEER_STEP == 0
              hca = [msg for msg in sends if msg[0] == 0x126 and msg[2] == ci.CC.CAN.pt]
              eps = [msg for msg in sends if msg[0] == 0x9F and msg[2] == ci.CC.CAN.cam]
              self.assertEqual(len(hca), int(steer_frame))
              self.assertEqual(len(eps), int(steer_frame and stock_hca))
              if not lat_active:
                self.assertEqual(actuators.torqueOutputCan, 0)
              if eps:
                eps_parser.update([(now_nanos, eps)])
                simulated = min(abs(actuators.torqueOutputCan * 2), ci.CC.CCP.STEER_MAX)
                expected = max(simulated, abs(ci.CS.out.steeringTorque))
                self.assertEqual(eps_parser.vl["LH_EPS_03"]["COUNTER"], ci.CS.eps_stock_values["COUNTER"])
                self.assertEqual(eps_parser.vl["LH_EPS_03"]["EPS_Lenkmoment"], expected)
                if expected:
                  self.assertEqual(eps_parser.vl["LH_EPS_03"]["EPS_VZ_Lenkmoment"], int(direction < 0))


class TestVolkswagenStandstillSignals(unittest.TestCase):
  @staticmethod
  def make_interface(platform):
    fingerprint = {bus: {} for bus in range(4)}
    cp = CarInterface.get_params(platform, fingerprint, [], False, False, False)
    cp_sp = CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False)
    cp_ic = CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False)
    return CarInterface(cp, cp_sp, cp_ic), CANPacker(DBC[platform][Bus.pt])

  def test_meb_motion_state_and_gen2_hms(self):
    for platform in (CAR.CUPRA_BORN_MK1, CAR.VOLKSWAGEN_ID3_MK2):
      with self.subTest(platform=platform):
        ci, packer = self.make_interface(platform)
        for motion_state in range(4):
          msg = packer.make_can_msg("ESC_50", 0, {"Motion_State": motion_state})
          ci.update([(motion_state + 1, [msg])])
          self.assertEqual(ci.CS.esp_standstill, motion_state == 3)
          self.assertEqual(ci.CS.esp_hold_confirmation, motion_state == 3 if platform == CAR.CUPRA_BORN_MK1 else False)

        if platform == CAR.VOLKSWAGEN_ID3_MK2:
          for hms_status in (0, 1, 2):
            msg = packer.make_can_msg("VMM_02", 0, {"HMS_Status": hms_status})
            ci.update([(hms_status + 5, [msg])])
            self.assertEqual(ci.CS.esp_hold_confirmation, hms_status == 1)

  def test_mqb_evo_standstill(self):
    ci, packer = self.make_interface(CAR.VOLKSWAGEN_GOLF_MK8)
    for standstill in (0, 1):
      msg = packer.make_can_msg("ESC_50", 0, {"Standstill": standstill})
      ci.update([(standstill + 1, [msg])])
      self.assertEqual(ci.CS.esp_standstill, bool(standstill))


class TestVolkswagenCruiseButtonManagement(unittest.TestCase):
  def test_fork_platforms_use_single_button_frame_on_existing_bus(self):
    for platform, legacy_can in ((CAR.CUPRA_BORN_MK1, mebcan), (CAR.VOLKSWAGEN_ID3_MK2, mebcan),
                                 (CAR.VOLKSWAGEN_GOLF_MK8, mebcan), (CAR.VOLKSWAGEN_CADDY_MK3, pqcan)):
      with self.subTest(platform=platform):
        ci, packer = TestVolkswagenStandstillSignals.make_interface(platform)
        cs, controller = ci.CS, ci.CC
        cc, cc_sp = structs.CarControl(), structs.CarControlSP()
        cc_sp.intelligentCruiseButtonManagement.sendButton = structs.IntelligentCruiseButtonManagement.SendButtonState.increase
        cs.gra_stock_values = {"COUNTER": 5}
        cs.out.cruiseState.enabled = True
        bus = controller.CAN.pt if platform == CAR.VOLKSWAGEN_CADDY_MK3 else controller.CAN.ext

        with patch.object(legacy_can, "create_acc_buttons_control", return_value=(0x12B, b"", bus)) as button:
          assert not controller.update_icbm(cs, cc, cc_sp, packer, bus, 21, False)
          assert len(controller.update_icbm(cs, cc, cc_sp, packer, bus, 21, True)) == 1
          assert not controller.update_icbm(cs, cc, cc_sp, packer, bus, 22, False)
          cs.out.cruiseState.enabled = False
          assert not controller.update_icbm(cs, cc, cc_sp, packer, bus, 45, True)
          button.assert_called_once_with(packer, bus, cs.gra_stock_values, up=True, down=False)

  def test_coarse_mqb_burst_uses_fine_button_and_stops_on_cancel(self):
    ci, packer = TestVolkswagenStandstillSignals.make_interface(CAR.VOLKSWAGEN_GOLF_MK7)
    cs, controller = ci.CS, ci.CC
    cc, cc_sp = structs.CarControl(), structs.CarControlSP()
    request = cc_sp.intelligentCruiseButtonManagement
    request.sendButton = structs.IntelligentCruiseButtonManagement.SendButtonState.increase
    request.vTarget = 86
    cs.is_metric = True
    cs.out.cruiseState.enabled = True
    cs.out.cruiseState.speedCluster = 83 / 3.6
    cs.gra_stock_values = {"COUNTER": 15}
    bus = controller.CAN.ext

    with patch.object(mqbcan_ext, "create_acc_button_press", return_value=(0x12B, b"", bus)) as button:
      assert len(controller.update_icbm(cs, cc, cc_sp, packer, bus, 21, True)) == 1
      assert len(controller.update_icbm(cs, cc, cc_sp, packer, bus, 22, False)) == 1
      cc.cruiseControl.cancel = True
      assert not controller.update_icbm(cs, cc, cc_sp, packer, bus, 23, False)
      assert not controller.update_icbm(cs, cc, cc_sp, packer, bus, 24, False)
      assert button.call_args_list == [
        call(packer, bus, {"COUNTER": 15}, "GRA_Tip_Wiederaufnahme"),
        call(packer, bus, {"COUNTER": 16}, "GRA_Tip_Wiederaufnahme"),
      ]


class TestVolkswagenPlatformConfigs(unittest.TestCase):
  def test_kombi_01_is_mqb_evo_only_on_shared_meb_path(self):
    packer = CANPacker(DBC[CAR.VOLKSWAGEN_GOLF_MK8][Bus.pt])
    kombi = packer.make_can_msg("Kombi_01", 0, {"KBI_angez_Geschw": 64})
    for platform in (CAR.VOLKSWAGEN_ID3_MK1, CAR.VOLKSWAGEN_ID3_MK2, CAR.VOLKSWAGEN_GOLF_MK8, CAR.AUDI_A3_MK4):
      for present in (False, True):
        with self.subTest(platform=platform, present=present):
          fingerprint = {bus: {} for bus in range(4)}
          if present:
            fingerprint[0][0x30B] = 8
          cp = CarInterface.get_params(platform, fingerprint, [], False, False, False)
          cp_sp = CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False)
          cp_ic = CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False)
          ci = CarInterface(cp, cp_sp, cp_ic)
          ci.update([])  # Register the signals used by CarState.
          cs, _, _ = ci.update([(1, [kombi] if present else [])])
          expected = present and platform in (CAR.VOLKSWAGEN_GOLF_MK8, CAR.AUDI_A3_MK4)
          self.assertEqual(bool(cp.flags & VolkswagenFlags.KOMBI_PRESENT), expected)
          self.assertAlmostEqual(cs.vEgoCluster, 64 / 3.6 if expected else cs.vEgo, places=5)

  def test_flag_values_are_unique(self):
    values = [flag.value for flag in VolkswagenFlags.__members__.values()]
    self.assertEqual(len(values), len(set(values)))

  def test_bsm_does_not_change_platform(self):
    fingerprint = {bus: {} for bus in range(4)}
    fingerprint[0][0x24C] = 8  # MEB_Side_Assist_01
    meb_cp = CarInterface.get_params(CAR.CUPRA_BORN_MK1, fingerprint, [], False, False, False)
    self.assertTrue(meb_cp.flags & VolkswagenFlags.HAS_BSM)
    self.assertFalse(meb_cp.flags & VolkswagenFlags.MQB_EVO)

    fingerprint[0].clear()
    mqb_evo_cp = CarInterface.get_params(CAR.VOLKSWAGEN_GOLF_MK8, fingerprint, [], False, False, False)
    self.assertTrue(mqb_evo_cp.flags & VolkswagenFlags.MQB_EVO)
    self.assertFalse(mqb_evo_cp.flags & VolkswagenFlags.HAS_BSM)

  def test_spare_part_fw_pattern(self):
    # Relied on for determining if a FW is likely VW
    for platform, ecus in FW_VERSIONS.items():
      with self.subTest(platform=platform.value):
        for fws in ecus.values():
          for fw in fws:
            assert SPARE_PART_FW_PATTERN.match(fw) is not None, f"Bad FW: {fw}"

  def test_chassis_codes(self):
    platforms = list(CAR)
    for i, platform in enumerate(platforms):
      with self.subTest(platform=platform.value):
        assert len(platform.config.wmis) > 0, "WMIs not set"
        assert len(platform.config.chassis_codes) > 0, "Chassis codes not set"
        assert all(CHASSIS_CODE_PATTERN.match(cc) for cc in
                   platform.config.chassis_codes), "Bad chassis codes"

        # Platforms may share chassis codes when their model years disambiguate the VIN.
        for comp in platforms[i + 1:]:
          if not (platform.config.wmis & comp.config.wmis and
                  platform.config.chassis_codes & comp.config.chassis_codes):
            continue

          model_years_overlap = (not platform.config.model_years or not comp.config.model_years or
                                 bool(platform.config.model_years & comp.config.model_years))
          assert not model_years_overlap, f"Ambiguous VIN attributes: {platform} and {comp}"

  def test_custom_fuzzy_fingerprinting(self):
    all_radar_fw = list({fw for ecus in FW_VERSIONS.values() for fw in ecus[Ecu.fwdRadar, 0x757, None]})

    for platform in CAR:
      for wmi in WMI:
        for chassis_code in platform.config.chassis_codes | {"00"}:
          for model_year in platform.config.model_years | {"0"}:
            with self.subTest(platform=platform.name, wmi=wmi, chassis_code=chassis_code, model_year=model_year):
              vin = ["0"] * 17
              vin[0:3] = wmi
              vin[6:8] = chassis_code
              vin[9] = model_year
              vin = "".join(vin)

              # Check a few FW cases - expected, unexpected
              for radar_fw in random.sample(all_radar_fw, 5) + [b'\xf1\x875Q0907572G \xf1\x890571', b'\xf1\x877H9907572AA\xf1\x890396']:
                should_match = ((wmi in platform.config.wmis and chassis_code in platform.config.chassis_codes) and
                                (not platform.config.model_years or model_year in platform.config.model_years) and
                                radar_fw in all_radar_fw)

                live_fws = {(0x757, None): {radar_fw}}
                matches = match_fw_to_car_fuzzy(live_fws, vin, FW_VERSIONS)

                expected_matches = {platform} if should_match else set()
                assert expected_matches == matches, "Bad match"
