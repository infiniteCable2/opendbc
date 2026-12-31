import hashlib
import math
import unittest
from types import SimpleNamespace

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.can.dbc import DBC
from opendbc.car.volkswagen.mebcan import create_aeb_control

# Captures are from a pre-2024 Born unless identified as ID.4 below.
DBCS = ("vw_meb_generated", "vw_meb_2024_generated")
LANES = ("Left", "Right", "Outer_Left", "Outer_Right")


def parse(name, addr, payload, bus=2):
  parser = CANParser(name, [(addr, 0)], bus)
  updated = parser.update([(1_000_000_000, [(addr, bytes.fromhex(payload), bus)])])
  assert addr in updated
  return parser.vl[addr]


class TestMebSignals(unittest.TestCase):
  def test_qfk_angle_and_status(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        for payload, angle, sign in (("7c121111018f000000801110", 280, 0), ("081c11111184800000401010", 260, 1)):
          start = parse(name, 0x13D, payload + "00" * 20, bus=0)
          self.assertEqual((start["LatCon_HCA_Status"], start["Init_92_Raw"]), (1, 1))
          self.assertAlmostEqual(start["Steering_Angle"], angle * 0.00906)
          self.assertEqual(start["Steering_Angle_VZ"], sign)
        active = parse(name, 0x13D, "4a17442012e7809000b01c00" + "00" * 20, bus=0)
        self.assertEqual((active["LatCon_HCA_Status"], active["LatCon_HCA_Accept"], active["Init_92_Raw"]), (4, 2, 0))
        self.assertEqual((active["Status_24_Raw"], active["Status_28_Raw"], active["Status_32_Raw"]), (0, 2, 2))
        self.assertEqual((active["Steering_Response_Raw"], active["Steering_Response_VZ_Raw"]), (16, 1))
        self.assertAlmostEqual(active["Steering_Angle"], 459 * 0.00906)
        self.assertAlmostEqual(active["Curvature"], 231 * 6.7e-6)
        self.assertEqual(active["Curvature_VZ"], 1)

  def test_qfk_id4_mk1(self):
    msg = parse(DBCS[0], 0x13D, "4f1e2c0302c21f810030df03" + "00" * 20, bus=0)
    self.assertEqual((msg["Status_19_Raw"], msg["Status_23_Raw"]), (1, 0))
    self.assertEqual((msg["Status_24_Raw"], msg["Status_28_Raw"], msg["Status_32_Raw"]), (3, 0, 2))
    self.assertNotIn("Curvature_Copy_Raw", msg)
    self.assertNotIn("Steering_Response_2_Raw", msg)

  def test_qfk_id4_mk2(self):
    # Captures with opposite signs in the two new fields, a response above 127 and status 7.
    for payload, curvature, sign, response, response_sign, status in (
      ("841044033234810000402600340102", 308, 1, 2, 0, 3),
      ("6d1a4403422100840080030021000c", 33, 0, 12, 1, 3),
      ("aa5244030242082f00300101420884", 2114, 0, 132, 0, 3),
      ("231e7707376e808100500e006e0000", 110, 1, 0, 0, 7),
    ):
      with self.subTest(payload=payload):
        msg = parse(DBCS[1], 0x13D, payload + "00" * 17, bus=0)
        self.assertEqual(msg["Status_24_Raw"], status)
        self.assertAlmostEqual(msg["Curvature"], curvature * 6.7e-6)
        self.assertEqual(msg["Curvature_VZ"], sign)
        self.assertEqual((msg["Curvature_Copy_Raw"], msg["Curvature_Copy_VZ_Raw"]), (curvature, sign))
        self.assertEqual((msg["Steering_Response_2_Raw"], msg["Steering_Response_2_VZ_Raw"]), (response, response_sign))

  def test_em1_wheel_speed_pair(self):
    # EM1_01 on bus 1 and time-matched ESC_51 on bus 0. No common conversion to km/h assumed.
    for dbc, frame, esc, expected in (
      (DBCS[0], "261097f880c3addbd58435b52f35b52ffcdf19aa434df7050000000000000000",  # ID.4 MK1
       "870900007e004006e408420ab108870912001000000000000200000000000000000000f40140ffeb7f43c93b82af421f", (413, 469)),
      (DBCS[1], "d31fa8a97fc7abbe358a2ff61c2ff61cfc5f229cc38b9f630700000000000000",  # ID.4 MK2
       "020900007e004006f20b030a390c710a5e001000000000fefe0000000000000000e0fff40140ffeb7f73494822984024" + "00" * 16, (549, 462)),
      (DBCS[0], "0a1917188003b0f4258135b52f35b52ffcbf2740444df7050000000000000000",
       "240d00007e004006b70ced0ab80c4f0b00100000000000000100000000000000000000f40140ffeb7fc5095d82af421f", (635, 544)),
      (DBCS[0], "8712e8a87f9fac0d468635b52f35b52ffcff1324434df7050000000000000000",
       "a90b00007e00400690064a081507c80821000000000000002a00000000000000000000f40140ffeb7f33493182af421f", (319, 402)),
    ):
      with self.subTest(dbc=dbc, frame=frame):
        motor = parse(dbc, 0xC0, frame, bus=1)
        wheels = parse(dbc, 0xFC, esc, bus=0)
        left, right = motor["Wheel_Speed_Left_Raw"], motor["Wheel_Speed_Right_Raw"]
        self.assertEqual((left, right), expected)
        self.assertGreater((left - right) * (wheels["HL_Radgeschw"] - wheels["HR_Radgeschw"]), 0)

  def test_meb_drive_load(self):
    # ID.4 MK1, ID.4 MK2, Born. The fourth field only varies on the MK2.
    cases = (
      (DBCS[0], "89029aade5a61c95eb7f3d05009addfffd0f007d00fa5fffeb1f040000000000", (3674, 3667, 3668)),
      (DBCS[1], "100dfddf2a0329ac6c8e9da51ffddfffc8d1063264fa9ffee71f140000000000" + "00" * 16, (4781, 5249, 4784, 4557)),
      (DBCS[0], "be05fd6f3f15a802ed7fa10400fddffffd0f007d00fa5fffeb1f040000000000", (5110, 5130, 5130)),
    )
    for name, payload, expected in cases:
      with self.subTest(dbc=name, payload=payload):
        self.assertEqual(DBC(name).msgs[0xF6].size, len(bytes.fromhex(payload)))
        msg = parse(name, 0xF6, payload, bus=1)
        self.assertEqual(tuple(msg[f"MEB_Antrieb_{i:02d}_Raw"] for i in range(1, len(expected) + 1)), expected)
        self.assertEqual("MEB_Antrieb_04_Raw" in msg, name == DBCS[1])

  def test_meb_energy_fields(self):
    # EM1_01, MEB_Energie_01 and MEB_Energie_02 in the same sampling interval.
    cases = (
      (DBCS[0], "d01d3917803bb0f4b57835b52f35b52ffccf25be444df7050000000000000000", "262a09d941ca2a5f",
       "00000000f00300000000fe000000000000fb009c00feef350000000000000000", (1849, 12347, 3049, 16857, 2762, 1522, 862)),  # ID.4 MK1
      (DBCS[1], "3b1609da7f79b293d59dbcb5300e5630fcef4c98c98bdd630700000000000000", "c92009772f9a5a59",
       "44080000f00300000000fe000000000000c6009400feaf900000000000000000", (2569, 12921, 2855, 12151, 2714, 1429, 2314)),  # ID.4 MK2
      (DBCS[0], "6c10dad97f4fbec4b5b4105536102535fc5f5fec0b44cb060000000000000000", "2a2d09a82fb38a5c",
       "00000000f00300000000fe000000000000fb00b400fe1faa0000000000000000", (2522, 15951, 2953, 12200, 2739, 1480, 2721)),
    )
    for name, motor, energy, load, expected in cases:
      with self.subTest(dbc=name, motor=motor):
        a = parse(name, 0xC0, motor, bus=1)
        b = parse(name, 0xCF, energy, bus=1)
        c = parse(name, 0x14A, load, bus=1)
        self.assertEqual((a["MEB_Last_01_Raw"], a["MEB_Drehzahl_01_Raw"], a["MEB_HV_Pegel_01_Raw"],
                          b["MEB_Last_02_Raw"], b["MEB_HV_Pegel_02_Raw"], b["MEB_HV_Pegel_03_Raw"], c["MEB_Last_03_Raw"]), expected)

  def test_meb_speed_proxies(self):
    for name, eml, speed, expected in (
      (DBCS[0], "ca43baff2570087400e8fec817a0807e4c195756101846c8fefc7f571fee06f004be05", "000000000000c013", 79),  # ID.4 MK1
      (DBCS[1], "815bcb0126e0087400e8fe0fc35f7f7e5ca23a09005041c8fe6a7f081fee06d089be05", "0000000000004027", 157),  # ID.4 MK2
      (DBCS[0], "392cccfa25fc281c00e8fe89dedf7f7ea8438e2c002015c8fea17f1b1fee06900bc205", "000000000000402e", 185),
    ):
      with self.subTest(dbc=name, speed=speed):
        self.assertEqual(parse(name, 0x20A, eml + "00" * 29, bus=0)["MEB_Geschw_01_Raw"], expected)
        self.assertEqual(parse(name, 0x260, speed, bus=1)["MEB_Geschw_02_Raw"], expected)

  def test_esc_speed_variants(self):
    born = "d20900007e004006fd3e0d3fa33eb23e00000000000000000000000000000000000000f40140ffeb7f34d13684af421f"
    mk2 = "fe0800007e0040062c3b823b3a3a633a29001000000000fefe0000000000000000e0fff40140ffeb7f1f10ea7300a13e" + "00" * 16
    msg = parse(DBCS[0], 0xFC, born, bus=0)
    self.assertEqual(msg["MEB_Geschw_03_Raw"], 4315)
    self.assertNotIn("MEB_Geschw_04_Raw", msg)
    self.assertNotIn("MEB_Geschw_05_Raw", msg)
    msg = parse(DBCS[1], 0xFC, mk2, bus=0)
    self.assertEqual((msg["MEB_Geschw_03_Raw"], msg["MEB_Geschw_04_Raw"], msg["MEB_Geschw_05_Raw"]), (4008, 4103, 4008))

  def test_eml_steering_raw(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        for payload, expected in (("ba213f0e261a383800e87e51da37d17e501e7d791068d7c8fea08e453cee037081be05", (2641, 893, 836, 15429)),
                                  ("3ad3c1df251a381400e87e15418c237ef4b6915d10246fc8fe51724c03ee036801cb05", (277, 196, 142, 844))):
          eml = parse(name, 0x20A, payload + "00" * 29, bus=0)
          keys = ("Tick_88_Raw", "Steering_A_Raw", "Steering_B_Raw", "Steering_216_Raw")
          self.assertEqual(tuple(eml[key] for key in keys), expected)

  def test_eml_acceleration_raw(self):
    # Matched ESC_50 lateral counts, one 50 Hz sample before EML_06.
    # Bit 33 can be high with negative yaw or low with positive yaw.
    for dbc, payload, longitudinal, lateral, esc_count, yaw in (
      (DBCS[0], "a52e3e092626081800e8fee9a8df7e7efc1bc92000e081c8feb17fdc1eee061882c205", 994, 1042, 131, 32689),
      (DBCS[0], "123ec4fa2515081400e8fe69c161877ea08b4b1f00f880c8fe0e813021ee062801c005", 1091, 1013, 125, 33038),
      (DBCS[0], "14e9bd06260e097400e8fe880660807e44ac5e2e00b061c8feca7f461fee06e00bc005", 990, 1037, 130, 32714),  # ID.4 MK1
      (DBCS[1], "c5ccc1f52516097400e87eefe0df7f7e7c40a2130020e0c8fe29802a1fee03300cc005", 1052, 1003, 123, 32809),  # ID.4 MK2
    ):
      with self.subTest(dbc=dbc, payload=payload):
        msg = parse(dbc, 0x20A, payload + "00" * 29, bus=0)
        self.assertEqual(msg["Longitudinal_Accel_Raw"], longitudinal)
        self.assertEqual(msg["Lateral_Accel_Raw"], lateral)
        self.assertEqual(lateral, 1023 + (esc_count - 127) * 4905 // 1000)
        self.assertNotIn("Yaw_Rate_VZ", msg)
        self.assertAlmostEqual(msg["Yaw_Rate"], yaw * .007 - 229.34)

  def test_eml_odometry(self):
    # Consecutive 20 ms frames: X wrap (ID.4 MK1), Y wrap (ID.4 MK2), heading wrap and negative travel (Born).
    keys = ("Odometry_Speed_Raw", "Odometry_X_Raw", "Odometry_Y_Raw", "Odometry_Heading_Raw")
    for dbc, before, after, expected, step in (
      (DBCS[0], "ea7dbff52572085800e8fe131da0807e70002e3200a82dc8fe6380581fee060005be05",
       "d96ebff52572085800e8fe1d1da0807e68f9a93100a82dc8fe6680561fee060005be05", (2162, 28, 12846, 2922), (-66, -133, 0)),
      (DBCS[1], "8983c4ff2562197400e8fe5ad89f7f7e58a4bf0000f03ec8fe8f7f111fee03908fc205",
       "a084c3ff2562197400e8fe64d89f7f7e2ca4823d00f03ec8fe927f101fee03908fc205", (2402, 10518, 191, 4028), (-11, -445, 0)),
      (DBCS[0], "6f4d438126a8481800e8fed30ae5937e08a8491000ecffc8fee090cb24ee03e007ba05",
       "c76e438126a9481800e8fedd0aa5937ebca44910006400c8fecd90c124ee03e007ba05", (2216, 10754, 4169, 16379), (-211, 0, 30)),
      (DBCS[0], "540640fd25f9071c00e87e1eecd9667e785d121f00608310fe40814818ee0d6800c305",
       "ca0740fd25f8071c00e87e280c5a677e605d111f00688319fe3d816b18ee0d6800c305", (2041, 5982, 7954, 8408), (-6, -1, 2)),
    ):
      with self.subTest(dbc=dbc, before=before):
        a, b = (parse(dbc, 0x20A, frame + "00" * 29, bus=0) for frame in (before, after))
        self.assertEqual(tuple(a[k] for k in keys), expected)
        self.assertEqual((b["Tick_88_Raw"] - a["Tick_88_Raw"]) % 4095, 10)
        dx, dy, dh = ((b[k] - a[k] + n // 2) % n - n // 2 for k, n in zip(keys[1:], (16000, 16000, 16384), strict=True))
        self.assertEqual((dx, dy, dh), step)
        heading = (a["Odometry_Heading_Raw"] + dh / 2 - 8192) * math.tau / 16384
        travel = dx * math.cos(heading) + dy * math.sin(heading)
        self.assertAlmostEqual(travel, (a["Odometry_Speed_Raw"] - 2048) * 1.25, delta=7)
        self.assertAlmostEqual(dy * math.cos(heading) - dx * math.sin(heading), 0, delta=2)

  def test_camera_09_fragments(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        self.assertEqual(DBC(name).msgs[0x17335B10].size, 8)
        # Both generations also send short control frames on the same address.
        ctrl = parse(name, 0x17335B10, "30040a")
        self.assertEqual((ctrl["Frame_Kind_Raw"], ctrl["Control_Subtype_Raw"], ctrl["Control_Data_0_Raw"]), (1, 4, 10))
        head = parse(name, 0x17335B10, "8008300378070800")  # ID.4 MK2
        self.assertEqual((head["Frame_Kind_Raw"], head["Stream_Bit_Raw"], head["Payload_Length"], head["Start_Code_Raw"]), (4, 0, 8, 0x3003))
        end = parse(name, 0x17335B10, "c000000000")
        self.assertEqual((end["Frame_Kind_Raw"], end["Stream_Bit_Raw"], end["Fragment_Index"]), (6, 0, 0))

    # Born, stream 1. The text crosses a fragment boundary.
    head = parse(DBCS[0], 0x17335B10, "90194011ff0f060f")
    self.assertEqual((head["Stream_Bit_Raw"], head["Payload_Length"], head["Start_Code_Raw"], head["Start_Data_3_Raw"]), (1, 25, 0x4011, 15))
    data = bytearray(int(head[f"Start_Data_{j}_Raw"]) for j in range(4))
    for i, frame in enumerate(("d0e10bf4a11a0000", "d1a16d61702e6d61", "d26e696665737400")):
      part = parse(DBCS[0], 0x17335B10, frame)
      self.assertEqual((part["Frame_Kind_Raw"], part["Stream_Bit_Raw"], part["Fragment_Index"]), (6, 1, i))
      data.extend(int(part[f"Fragment_Data_{j}_Raw"]) for j in range(7))
    self.assertEqual(len(data), head["Payload_Length"])
    self.assertTrue(data.endswith(b"map.manifest\x00"))

  def test_camera_10_transport(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        head = parse(name, 0x17335B11, "8fa24010011dad07")
        self.assertEqual((head["Frame_Kind_Raw"], head["Stream_Bit_Raw"], head["Payload_Length"], head["Start_Code_Raw"]), (4, 0, 4002, 0x4010))
        # Synthetic data for a rollover and a short last fragment.
        for frame, index in (("cfab000000000000", 15), ("c0ab000000000000", 0), ("cbab", 11)):
          part = parse(name, 0x17335B11, frame)
          self.assertEqual((part["Frame_Kind_Raw"], part["Fragment_Index"], part["Fragment_Data_0_Raw"]), (6, index, 0xab))

  def test_lane_blocks(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        # Night, +619.011 s. C0 in the left block is a boundary, not the midpoint.
        lane = parse(name, 0x183, "000000b0f300001a0580000880ff00000380000880ff000028af7ae1008d38e9" +
                                 "70f97e041882961123d680e5577f6d13dd4c7990887992099c8280d777847209")
        other = parse(name, 0x234, "00e0fb3e4d2693010080008000800000000000000000a00fc4e900904c2603c8" +
                                  "8853e8c3ab5e64490028a3610a5152c680ff0700000000000000000000000000")
        self.assertNotIn("Lane_Center_Offset", lane)
        self.assertEqual([lane[f"Lane_{side}_Offset"] for side in LANES], [1.4375, -1.86328125, 4.86328125, -5.390625])
        self.assertEqual([lane[f"Lane_{side}_Range_Raw"] for side in LANES], [175, 189, 141, 156])
        self.assertEqual([other[f"Lane_{side}_Range_Raw"] for side in LANES], [175, 189, 133, 148])
        self.assertEqual([lane[f"Lane_{side}_Type_Raw"] for side in LANES], [2, 2, 1, 1])
        self.assertEqual([lane[f"Lane_{side}_Status_Raw"] for side in LANES], [1, 3, 1, 1])
        self.assertEqual([lane[f"Lane_Left_C{i}_Raw"] for i in (1, 2, 3)], [2031, 2052, 2081])
        # A construction zone on the second drive. Masking to three bits would turn 10 into 2.
        special = parse(name, 0x183, "00000070ee00004b0680000880ff00800280000880ff0000006cd800289478a0" +
                                    "c3897ff55780945390867ff557806e53b81a7f0b187a8d373b568431c77d802f")
        self.assertEqual([special[f"Lane_{side}_Type_Raw"] for side in LANES], [10, 10, 6, 5])

  def test_lane_sentinels(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        labels = CANDefine(name).dv[0x183]
        for byte, distance, kind in (("00", 0, 0), ("ff", 511, 31)):
          lane = parse(name, 0x183, byte * 64)
          for side in LANES:
            key = f"Lane_{side}_Range_Raw"
            self.assertIn(distance, labels[key])
            self.assertEqual(lane[key], distance)
            self.assertEqual(lane[f"Lane_{side}_Type_Raw"], kind)

  def test_object_fields(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        # Camera_12 at night +618.701 s, and an empty report from the other route.
        obj = parse(name, 0x1A555592, "beff33feff477e00")
        empty = parse(name, 0x1A555592, "feffffffffff7f00")
        labels = CANDefine(name).dv[0x1A555592]
        for side, distance, speed in (("Same", 6, 31), ("Left", 63, 63), ("Right", 8, 31)):
          for field, raw in (("Long_Distance", distance), ("Rel_Velo", speed)):
            key = f"{side}_Lane_{field}_Raw"
            self.assertEqual(obj[key], raw)
            self.assertEqual(empty[key], 63)
            self.assertEqual(labels[key][63], "UNAVAILABLE")
        # Independent bit pattern to detect swapped slots or overlapping fields.
        packed = sum(i << (1 + (i - 1) * 6) for i in range(1, 10))
        obj = parse(name, 0x1A555592, packed.to_bytes(8, "little").hex())
        for side, start, speed in (("Same", 4, 3), ("Left", 6, 2), ("Right", 8, 1)):
          self.assertEqual(obj[f"{side}_Lane_Long_Distance_Raw"], start)
          self.assertEqual(obj[f"{side}_Lane_Extra_Raw"], start + 1)
          self.assertEqual(obj[f"{side}_Lane_Rel_Velo_Raw"], speed)

  def test_acceleration(self):
    key = "Same_Lane_01_Rel_Accel_Est"
    for name in DBCS:
      with self.subTest(dbc=name):
        sample = parse(name, 0x24F, "000013006000e01843521e8700000000000000005b63db860000000000000000" +
                                   "90d3023100000000000000000000000000000000000000000000000000000000")
        self.assertEqual(sample["Same_Lane_01_ObjectID"], 19)
        self.assertEqual(sample[key], 2.0)
        self.assertEqual(parse(name, 0x24F, "00000bb00580662d9fd19f7f000000002d825c80fda29f7e000000007a251c7e" +
                                           "7f0e211000000000000000000000000000000000000000000000000000000000")[key], -0.125)
        self.assertEqual(CANDefine(name).dv[0x24F][key][0], "NO_OBJECT")
        self.assertEqual(parse(name, 0x24F, "00" * 64)["Same_Lane_01_ObjectID"], 0)

  def test_awv_status(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        sample = parse(name, 0xDB, "d6af00f0fefe0000fc0fffc01f00000002" + "00" * 31)
        self.assertEqual([sample[k] for k in ("AEB_Object_Status", "VRU_Detected", "AWV_Unavailable", "AEB_Object_Status_B")], [2, 1, 0, 0])
        other = parse(name, 0xDB, "a63c008efefe0000fc0ffdc03f00000002" + "00" * 31)
        self.assertEqual([other[k] for k in ("AEB_Object_Status", "VRU_Detected", "AEB_Object_Status_B")], [3, 0, 6])
        self.assertEqual(DBC(name).msgs[0xDB].sigs["AEB_Object_Status_B"].start_bit, 24)

  def test_inactive_awv_payloads_unchanged(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        packer = CANPacker(name)
        payloads = [create_aeb_control(packer, 2, SimpleNamespace(flags=0))[1] for _ in range(32)]
        self.assertEqual(hashlib.sha256(b"".join(payloads)).hexdigest(), "5ce540730a1b322106d640751264a12203baab35181e0c7ee9d8a4cf39296fc6")
