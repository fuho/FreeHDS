"""Stop on a serial decode match, one Single at a time. Gaps can hide one-off events.

Choose the protocol, trigger and timebase on the scope first. Each attempt replaces
the displayed record. Leave Save on Single off and the scope screen open.

    python tools/host/packethunt.py --address 0x50
    python tools/host/packethunt.py --data "48 69" --captures 10
    python tools/host/packethunt.py --error nack --timeout 15
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass

if __package__:
    from .hds25s import HDS25S, HDS25SError
else:
    from hds25s import HDS25S, HDS25SError


# src/decode/decode.h. The meaning of STOP, ACK and PARITY depends on the protocol.
FRAMING, PARITY, START, STOP, ACK, ADDR = 1, 2, 4, 8, 16, 32
CMD, GAP = 1 << 10, 1 << 11
BYTE_STREAMS = {"UART", "RS232", "RS485", "SPI", "I2C", "CAN", "LIN", "MODBUS", "ONEWIRE"}
MAX_ADDRESS = {"I2C": 0x7F, "LIN": 0x3F, "CAN": 0x1FFFFFFF, "MODBUS": 0xFF, "MDIO": 31}
CHECKS = {"CAN", "LIN", "MODBUS", "ONEWIRE"}
Item = tuple[int, int, int, int, str]


def errors(proto: str, flags: int) -> set[str]:
    result = set()
    if flags & (FRAMING | GAP):
        result.add("framing")
    if flags & PARITY:
        result.add("crc" if proto in CHECKS and flags & STOP else "parity")
    # I2C has an ACK bit after every complete byte. On CAN it's on the CRC item only.
    if not flags & ACK and ((proto == "I2C" and not flags & FRAMING) or
                            (proto in ("CAN", "MDIO") and flags & STOP) or
                            (proto == "ONEWIRE" and flags & START)):
        result.add("nack")
    return result


@dataclass(frozen=True)
class Target:
    address: int | None = None
    data: bytes | None = None
    error: str | None = None

    def check(self, proto: str):
        if self.address is not None:
            if proto not in MAX_ADDRESS or not 0 <= self.address <= MAX_ADDRESS[proto]:
                raise ValueError(f"unsupported or out-of-range address for {proto}")
        if self.data is not None and (proto not in BYTE_STREAMS or not 1 <= len(self.data) <= 200):
            raise ValueError(f"need 1 to 200 payload bytes and a byte-oriented decoder, got {proto}")
        if self.error == "nack" and proto not in ("I2C", "CAN", "MDIO", "ONEWIRE"):
            raise ValueError(f"{proto} has no acknowledgement")
        if self.error == "crc" and proto not in CHECKS:
            raise ValueError(f"{proto} has no CRC or checksum")
        if self.error == "parity" and proto not in ("UART", "RS232", "RS485", "LIN", "MODBUS"):
            raise ValueError(f"{proto} has no parity")

    def find(self, proto: str, items: list[Item]) -> list[Item]:
        """Return the matching rows. Never join data across records or explicit frame boundaries."""
        payload = bytearray()
        for i, item in enumerate(items):
            _, _, value, flags, _ = item
            if self.error:
                found = errors(proto, flags)
                if self.error in found or (self.error == "any" and found):
                    return [item]
            elif self.address is not None:
                if flags & ADDR and not flags & FRAMING:
                    if proto == "I2C":
                        value >>= 1  # drop R/W
                    elif proto in ("LIN", "MDIO"):
                        value &= MAX_ADDRESS[proto]  # drop PID parity or register and operation
                    if value == self.address:
                        return [item]
            elif self.data is not None:
                if flags & (ADDR | CMD | START | GAP | FRAMING | PARITY) or (flags & STOP and proto != "I2C"):
                    payload.clear()
                    continue
                payload.append(value)
                if payload.endswith(self.data):
                    return items[i + 1 - len(self.data):i + 1]
                if flags & STOP:  # an I2C STOP belongs to the last data byte
                    payload.clear()
            else:
                return [item]
        return []


def stopped_decode(scope, proto, deadline):
    # TRIG:STAT? can still show the previous STOP until the next scope poll (20 ms).
    # Invalidate the decode only after stop. Otherwise the running screen can refill it.
    while True:
        time.sleep(0.05)
        if time.monotonic() >= deadline:
            raise HDS25SError("timed out waiting for a Single trigger")
        if scope.trigger_status() == "STOP":
            break
    if scope.query("TRIG:SWE?") != "SING" or scope.query("DEC:PROT?") != proto:
        raise HDS25SError("sweep or decoder changed during hunt")
    scope.write(f"DEC:PROT {proto}")  # same protocol, marks the cached result stale
    while time.monotonic() < deadline:
        fields = scope.query("DEC:RES?").split(",")
        state = fields[0]
        if state in ("NONE", "BUSY"):
            time.sleep(0.05)
            continue
        if len(fields) < 10 or fields[1] != proto or state not in ("OK", "NOSIGNAL"):
            raise HDS25SError(f"cannot decode {proto}: {','.join(fields)}")
        rows = scope.decode_items() if state == "OK" else []
        if len(rows) != int(fields[2]) or scope.trigger_status() != "STOP":
            raise HDS25SError("record changed during decode")
        return rows, fields[9] == "1"
    raise HDS25SError("timed out waiting for a fresh decode")


def hunt(scope, target: Target, captures: int, timeout: float):
    if captures < 1 or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("use a positive capture count and timeout")
    identity = scope.query("*IDN?").split(",")
    if len(identity) != 4 or identity[0] != "FreeHDS" or not identity[3][:1].isdigit():
        raise HDS25SError("requires the FreeHDS main image")
    if scope.query("SYST:MODE?") != "SCOP":
        raise HDS25SError("open the scope screen first")
    if scope.query("ACQ:MODE?") != "RTIM":
        raise HDS25SError("turn off segmented acquisition before hunting")
    proto = scope.query("DEC:PROT?")
    if proto not in BYTE_STREAMS | {"IR", "MDIO", "WS2812"}:
        raise HDS25SError("choose a serial decoder first")
    target.check(proto)
    if scope.query("SAV:SHOT:SING?") != "0":
        raise HDS25SError("turn off Save on Single before hunting")
    sweep = scope.query("TRIG:SWE?")
    if sweep not in ("AUTO", "NORM", "SING"):
        raise HDS25SError("unknown sweep")
    overflow = 0
    stopped = False
    try:
        for attempt in range(1, captures + 1):
            stopped = False
            scope.write("SING")
            items, clipped = stopped_decode(scope, proto, time.monotonic() + timeout)
            stopped = True
            overflow += clipped
            match = target.find(proto, items)
            if match:
                return attempt, match, overflow
        return captures, [], overflow
    except KeyboardInterrupt:
        scope.link.drain()  # a reply interrupted in transit must not answer the cleanup queries
        raise
    finally:
        # A first STOP can wait for an in-progress long record. A second cancels that wait.
        # TRIG:SWE while stopped preserves the display. HDS25S.kept() would issue RUN.
        if not stopped:
            for _ in range(2):
                scope.write("STOP")
                if scope.trigger_status() == "STOP":
                    break
            else:
                raise HDS25SError("could not confirm stop, check sweep on the scope")
        if sweep != "SING":
            scope.write(f"TRIG:SWE {sweep}")
            if scope.query("TRIG:SWE?") != sweep:
                raise HDS25SError(f"could not restore {sweep} sweep")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--any", action="store_true", help="any decoded item")
    group.add_argument("--error", choices=["any", "framing", "parity", "crc", "nack"], help="crc includes checksum")
    group.add_argument("--address", type=lambda s: int(s, 0), help="address or ID, decimal or 0x-prefixed")
    group.add_argument("--data", type=bytes.fromhex, help="payload bytes in hex")
    p.add_argument("--captures", type=int, default=20, help="maximum attempts (default 20)")
    p.add_argument("--timeout", type=float, default=5, help="seconds per capture including decode (default 5)")
    args = p.parse_args(argv)
    if args.captures < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        p.error("use a positive capture count and timeout")
    if args.data is not None and not 1 <= len(args.data) <= 200:
        p.error("use 1 to 200 payload bytes")
    try:
        with HDS25S(clock=False) as scope:
            n, match, clipped = hunt(scope, Target(args.address, args.data, args.error), args.captures, args.timeout)
        if clipped:
            print(f"Warning: decoder list overflowed on {clipped} capture(s). Some items were lost.", file=sys.stderr)
        if not match:
            print(f"No match in {n} capture(s). Events between records can be missed.")
            return 1
        print(f"Capture {n}, samples {match[0][0]}..{match[-1][1]}: " + " ".join(row[4] for row in match))
        return 0
    except KeyboardInterrupt:
        return 130
    except (HDS25SError, OSError, ValueError) as e:
        print(f"Packet hunt: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
