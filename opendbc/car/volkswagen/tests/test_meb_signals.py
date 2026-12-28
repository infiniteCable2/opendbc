import hashlib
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

  def test_eml_steering_raw(self):
    for name in DBCS:
      with self.subTest(dbc=name):
        for payload, expected in (("ba213f0e261a383800e87e51da37d17e501e7d791068d7c8fea08e453cee037081be05", (2641, 893, 836, 15429)),
                                  ("3ad3c1df251a381400e87e15418c237ef4b6915d10246fc8fe51724c03ee036801cb05", (277, 196, 142, 844))):
          eml = parse(name, 0x20A, payload + "00" * 29, bus=0)
          keys = ("Tick_88_Raw", "Steering_A_Raw", "Steering_B_Raw", "Steering_216_Raw")
          self.assertEqual(tuple(eml[key] for key in keys), expected)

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
        lane = parse(name, 0x183, "000000b0f300001a0580000880ff00000380000880ff000028af7ae1008d38e9"
                                 "70f97e041882961123d680e5577f6d13dd4c7990887992099c8280d777847209")
        other = parse(name, 0x234, "00e0fb3e4d2693010080008000800000000000000000a00fc4e900904c2603c8"
                                  "8853e8c3ab5e64490028a3610a5152c680ff0700000000000000000000000000")
        self.assertNotIn("Lane_Center_Offset", lane)
        self.assertEqual([lane[f"Lane_{side}_Offset"] for side in LANES], [1.4375, -1.86328125, 4.86328125, -5.390625])
        self.assertEqual([lane[f"Lane_{side}_Range_Raw"] for side in LANES], [175, 189, 141, 156])
        self.assertEqual([other[f"Lane_{side}_Range_Raw"] for side in LANES], [175, 189, 133, 148])
        self.assertEqual([lane[f"Lane_{side}_Type_Raw"] for side in LANES], [2, 2, 1, 1])
        self.assertEqual([lane[f"Lane_{side}_Status_Raw"] for side in LANES], [1, 3, 1, 1])
        self.assertEqual([lane[f"Lane_Left_C{i}_Raw"] for i in (1, 2, 3)], [2031, 2052, 2081])
        # A construction zone on the second drive. Masking to three bits would turn 10 into 2.
        special = parse(name, 0x183, "00000070ee00004b0680000880ff00800280000880ff0000006cd800289478a0"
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
        sample = parse(name, 0x24F, "000013006000e01843521e8700000000000000005b63db860000000000000000"
                                   "90d3023100000000000000000000000000000000000000000000000000000000")
        self.assertEqual(sample["Same_Lane_01_ObjectID"], 19)
        self.assertEqual(sample[key], 2.0)
        self.assertEqual(parse(name, 0x24F, "00000bb00580662d9fd19f7f000000002d825c80fda29f7e000000007a251c7e"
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
