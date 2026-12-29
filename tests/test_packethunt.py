"""Packet hunt with the real host decoder and an in-memory SCPI link."""
import contextlib
import io
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "host"))
import packethunt as ph
from hds25s import HDS25S, HDS25SError


def item(value, flags=0):
    return (3, 10, value, flags, f"{value:02X}")


class Match(unittest.TestCase):
    def test_address(self):
        for proto, wire, addr in (("I2C", 0xA1, 0x50), ("I2C", 0xA0, 0x50), ("LIN", 0x92, 0x12),
                                  ("CAN", 0x1234567, 0x1234567), ("MODBUS", 4, 4), ("MDIO", 0x20F09, 9)):
            with self.subTest(proto=proto, wire=wire):
                target = ph.Target(address=addr)
                target.check(proto)
                rows = [item(addr), item(wire, ph.ADDR)]
                self.assertEqual(target.find(proto, rows), rows[1:])
                self.assertFalse(target.find(proto, [item(wire, ph.ADDR | ph.FRAMING)]))

    def test_payload_boundaries(self):
        target = ph.Target(data=b"\xde\xad")
        rows = [item(0xDE, ph.ACK), item(0xAD, ph.STOP)]
        self.assertEqual(target.find("I2C", rows), rows)
        self.assertFalse(target.find("I2C", [item(0xDE, ph.STOP), item(0xAD)]))
        for flag in (ph.ADDR, ph.STOP, ph.CMD, ph.GAP, ph.FRAMING, ph.PARITY):
            self.assertFalse(target.find("MODBUS", [item(0xDE), item(0xAD, flag)]))
        self.assertFalse(target.find("CAN", [item(0xDE), item(0xDE, ph.ADDR), item(0xAD)]))

    def test_errors_by_protocol(self):
        for proto, flags, error in (("I2C", 0, "nack"), ("UART", 1, "framing"), ("UART", 2, "parity"),
                                    ("CAN", 26, "crc"), ("CAN", 8, "nack"), ("LIN", 10, "crc"),
                                    ("MODBUS", 2048, "framing"), ("ONEWIRE", 4, "nack")):
            with self.subTest(proto=proto, flags=flags):
                rows = [item(1, flags)]
                self.assertEqual(ph.Target(error=error).find(proto, rows), rows)
                self.assertEqual(ph.Target(error="any").find(proto, rows), rows)
        for proto, flags in (("CAN", 0), ("CAN", ph.ADDR), ("UART", 0), ("I2C", ph.ACK)):
            self.assertFalse(ph.Target(error="any").find(proto, [item(3, flags)]))
        self.assertFalse(ph.Target(error="nack").find("I2C", [item(1, ph.FRAMING)]))


class Link:
    binary = True

    def __init__(self):
        self.replies = {"*IDN?": "FreeHDS,HDS272S,TEST,0.26.0", "SYST:MODE?": "SCOP",
                        "SAV:SHOT:SING?": "0", "TRIG:SWE?": "NORM", "DEC:PROT?": "UART", "ACQ:MODE?": "RTIM"}
        self.writes = []
        self.records = [b"4,6,11,0,11\n", b"42,101,48,0,48\n"]
        self.active, self.waiting, self.overflow = False, False, False
        self.states = ["NONE", "BUSY"]
        self.index = -1
        self.pending = None
        self.decoded = False

    def drain(self):
        self.pending = None

    def close(self):
        pass

    def write(self, data, timeout_ms):
        cmd = data.decode().strip()
        if cmd.endswith("?"):
            self.pending = cmd
            return
        self.writes.append(cmd)
        if cmd == "SING":
            self.index += 1
            self.replies["TRIG:SWE?"] = "SING"
            self.active, self.decoded = True, False
        elif cmd == "STOP":
            self.active = self.writes[-2:] != ["STOP", "STOP"]  # model a deferred Stop
        elif cmd == "DEC:PROT UART" and not self.active:
            self.decoded = True
        elif cmd.startswith("TRIG:SWE ") and not self.active:
            self.replies["TRIG:SWE?"] = cmd.split()[1]
        else:
            raise AssertionError(cmd)

    def reply(self, timeout_ms):
        cmd = self.pending
        if cmd == "TRIG:STAT?":
            if self.active and self.waiting:
                return b"WAIT"
            self.active = False
            return b"STOP"
        if cmd == "DEC:RES?":
            if not self.decoded:
                raise AssertionError("using the previous decode")
            state = self.states.pop(0) if self.states else "OK"
            if state == "INTERRUPT":
                raise KeyboardInterrupt
            count = self.records[self.index].count(b"\n")
            return f"{state},UART,{count},5000000,115200,0,80,0,0,{int(self.overflow)},0".encode()
        if cmd == "DEC:DATA?":
            block = self.records[self.index]
            return f"#3{len(block):03}".encode() + block
        return self.replies[cmd].encode()


class Hunt(unittest.TestCase):
    def setUp(self):
        self.link = Link()
        self.scope = HDS25S(link=self.link, clock=False, lock=False)
        self.addCleanup(self.scope.close)
        clock = self.enterContext(patch.object(ph, "time"))
        clock.monotonic.side_effect = (n / 10 for n in range(500))

    def test_retry_and_leave_hit_stopped(self):
        result = ph.hunt(self.scope, ph.Target(data=b"H"), 10, 5)
        self.assertEqual(result, (2, [(42, 101, 0x48, 0, "48")], 0))
        self.assertEqual(self.link.writes, ["SING", "DEC:PROT UART"] * 2 + ["TRIG:SWE NORM"])

    def test_no_match_across_records(self):
        self.link.replies["TRIG:SWE?"] = "SING"
        self.assertEqual(ph.hunt(self.scope, ph.Target(data=b"\x11H"), 2, 5), (2, [], 0))
        self.assertEqual(self.link.writes[-1], "DEC:PROT UART")

    def test_timeout_and_interrupt(self):
        self.link.waiting = True
        with self.assertRaisesRegex(HDS25SError, "trigger"):
            ph.hunt(self.scope, ph.Target(), 2, 0.3)
        self.assertEqual(self.link.writes, ["SING", "STOP", "STOP", "TRIG:SWE NORM"])
        self.link.waiting = False
        self.link.states = ["INTERRUPT"]
        with self.assertRaises(KeyboardInterrupt):
            ph.hunt(self.scope, ph.Target(), 2, 5)
        self.assertEqual(self.link.writes[-1], "TRIG:SWE NORM")

    def test_decode_timeout(self):
        self.link.states = ["BUSY"] * 20
        with self.assertRaisesRegex(HDS25SError, "fresh decode"):
            ph.hunt(self.scope, ph.Target(), 2, 0.6)
        self.assertEqual(self.link.writes.count("SING"), 1)
        self.assertEqual(self.link.writes[-1], "TRIG:SWE NORM")

    def test_cli_hit_names_samples(self):
        out = io.StringIO()
        with patch.object(ph, "HDS25S", return_value=self.scope), contextlib.redirect_stdout(out):
            self.assertEqual(ph.main(["--data", "48"]), 0)
        self.assertIn("Capture 2, samples 42..101: 48", out.getvalue())

    def test_bad_decode(self):
        self.link.states = ["SLOW"]
        with self.assertRaisesRegex(HDS25SError, "SLOW"):
            ph.hunt(self.scope, ph.Target(), 2, 5)
        self.assertEqual(self.link.writes.count("SING"), 1)

    def test_no_signal_then_hit(self):
        self.link.records[0] = b""
        self.link.states = ["NOSIGNAL"]
        self.assertEqual(ph.hunt(self.scope, ph.Target(), 2, 5)[0], 2)

    def test_bad_settings_do_not_arm(self):
        for cmd, reply in (("*IDN?", "OWON,HDS272S,TEST,V3"), ("*IDN?", "FreeHDS,HDS25S,S,loader V1"),
                           ("SYST:MODE?", "DMM"), ("DEC:PROT?", "OFF"), ("SAV:SHOT:SING?", "1"),
                           ("ACQ:MODE?", "SEGM")):
            with patch.dict(self.link.replies, {cmd: reply}), self.assertRaises(HDS25SError):
                ph.hunt(self.scope, ph.Target(), 2, 5)
        for target in (ph.Target(address=8), ph.Target(data=b""), ph.Target(error="nack"), ph.Target(error="crc")):
            with self.assertRaises(ValueError):
                ph.hunt(self.scope, target, 2, 5)
        self.assertFalse(self.link.writes)

    def test_cli_miss_warns_on_overflow(self):
        self.link.overflow = True
        out, err = io.StringIO(), io.StringIO()
        with (patch.object(ph, "HDS25S", return_value=self.scope), contextlib.redirect_stdout(out),
              contextlib.redirect_stderr(err)):
            self.assertEqual(ph.main(["--data", "53", "--captures", "2"]), 1)
        self.assertIn("overflowed on 2", err.getvalue())
        self.assertIn("No match", out.getvalue())


if __name__ == "__main__":
    unittest.main()
