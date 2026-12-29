"""Offline stock TABLE.BIN layout checks. All data here is synthetic."""
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools/re"
sys.path.insert(0, str(TOOLS))
import calformulas as cal  # noqa: E402


def table(v3=True):
    size, base = (0x8EC, 0x1B8) if v3 else (0x83C, 0x1C0)
    data = bytearray(size)
    struct.pack_into("<20s20s20s20s", data, base, b"HDS200", b"V3.3.3" if v3 else b"V8.8.0",
                     b"PRIVATE-SERIAL", b"HDS272S_1" if v3 else b"HDS2-25S_1")
    struct.pack_into("<BB", data, base + 0x7C, 1, 2)
    struct.pack_into("<H", data, base + 0x46A, 2)
    if v3:
        struct.pack_into("<H", data, 0x1C0 + 0x46A, 65535)  # former misaligned read
        struct.pack_into("<h", data, base + 0x668, -65)
        data[-9:] = b"ZTRAILER!"
    return data


class Tables(unittest.TestCase):
    def run_cli(self, data, *args):
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "TABLE.BIN"
            file.write_bytes(data)
            r = subprocess.run([sys.executable, "-B", str(TOOLS / "calformulas.py"), "--table", str(file), *args],
                               capture_output=True, text=True)
            self.assertEqual(file.read_bytes(), data)
            self.assertNotIn("PRIVATE-SERIAL", r.stdout + r.stderr)
            self.assertNotIn("Traceback", r.stderr)
            return r

    def test_v333(self):
        data = table()
        rec = cal.table_record(data)
        self.assertEqual(rec.raw, data[0x1B8:0x8E4])
        self.assertEqual(rec.raw[-1:], b"Z")
        r = self.run_cli(data, "record")
        self.assertEqual(r.returncode, 0, r.stderr)
        for text in ("HDS272S_1", "0x1B8", "1836 bytes", "01/02", "ranges +0x46A = 2", "+0x668 unused"):
            self.assertIn(text, r.stdout)
        self.assertNotIn("outside", r.stdout)

    def test_v333_trim_flag(self):
        data = table()
        data[0x1B8 + 0x1E6] = 0x55
        for trim in (-65, -64, 64, 65):
            with self.subTest(trim=trim):
                struct.pack_into("<h", data, 0x1B8 + 0x668, trim)
                r = self.run_cli(data, "record")
                self.assertEqual(r.returncode, 0, r.stderr)
                self.assertIn("+0x668 = %d" % trim, r.stdout)
                self.assertEqual("outside" in r.stdout, abs(trim) > 64)
        data[0x1B8 + 0x1E6] = 0xFF
        self.assertIn("+0x668 unused", self.run_cli(data, "record").stdout)

    def test_v333_no_v8_calculation(self):
        for args in (("gen", "1", "0", "1000"), ("tdelay", "1ms"), ("trig", "0", "1"), ("check",)):
            with self.subTest(args=args):
                r = self.run_cli(table(), *args)
                self.assertEqual(r.returncode, 2)
                self.assertIn("supports 'record' only", r.stderr)
                self.assertFalse(r.stdout)

    def test_wrong_size_or_header(self):
        data = table()
        for bad in (data[:-1], data[:0x83C], data + b"x", bytes(len(data))):
            with self.assertRaises(SystemExit):
                cal.table_record(bad)
        for offset in (0, 0x14, 0x3C, 0x42):
            bad = table()
            bad[0x1B8 + offset] = 0
            with self.assertRaises(SystemExit):
                cal.table_record(bad)

    def test_v8_and_raw(self):
        data = table(False)
        rec = cal.table_record(data)
        self.assertEqual(rec.raw, cal.Record(data[0x1C0:]).raw)
        self.assertEqual(len(rec.raw), 0x674)
        r = self.run_cli(data, "record")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("HDS2-25S_1", r.stdout)
        self.assertIn("amplitude points", r.stdout)
        self.assertNotIn("V3.3.3", r.stdout)


if __name__ == "__main__":
    unittest.main()
