import hashlib
import unittest
from types import SimpleNamespace

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.can.dbc import DBC
from opendbc.car.volkswagen.mebcan import create_aeb_control

# All captures are from a pre-2024 Born. The second DBC checks the shared generator only.
DBCS = ("vw_meb_generated", "vw_meb_2024_generated")
LANES = ("Left", "Right", "Outer_Left", "Outer_Right")


def parse(name, addr, payload):
  parser = CANParser(name, [(addr, 0)], 2)
  updated = parser.update([(1_000_000_000, [(addr, bytes.fromhex(payload), 2)])])
  assert addr in updated
  return parser.vl[addr]


class TestMebSignals(unittest.TestCase):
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
