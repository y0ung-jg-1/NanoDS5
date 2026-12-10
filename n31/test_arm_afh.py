"""Exercise radio A/B selection through the linked TinyUSB and H4 drivers."""

import argparse
import json
import sys
import tempfile
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import Board, connect_peer, negotiate

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import benchmark_macos
from afh import DONE, ERROR, QUERY, READ_SENT, WRITE_QUEUED, issue, selected, snapshot

READ = bytes.fromhex("01 48 0c 00")
WRITE = bytes.fromhex("01 49 0c 01")


class Radio:
    def __init__(self, elf, speed):
        self.b = Board(elf)
        self.usb = USBHost(self.b, speed)
        self.usb.enumerate()
        negotiate(self.b, 15, 0, 0)
        connect_peer(self.b)
        self.b.receive(bytes.fromhex("04 0e 03 01 00 00"))
        self.usb.tick(1)
        self.usb.tick(251)
        self.usb.enumerate()
        self.usb.tick(252)
        self.usb.complete(0x83)
        self.mode = 1
        self.commands = []
        self.automatic = True
        self.fail_readback = False

    def ctrl_transfer(self, direction, req, value, iface, data, timeout):
        if direction & 0x80:
            if self.automatic:
                self.pump()
            return self.usb.control(direction, req, value, iface, data)
        self.usb.control(direction, req, value, iface, len(data), data)
        return len(data)

    def pump(self):
        for _ in range(3):  # queued write, read-back, then idle
            self.b.fifo_space = 1024
            cmd = self.b.service(252)
            if not cmd:
                return
            self.commands.append(cmd)
            if cmd == READ:
                self.b.complete(0x0C48, 0, bytes([self.mode]))
            else:
                assert cmd in (WRITE + b"\0", WRITE + b"\1")
                self.mode = cmd[-1]
                self.b.complete(0x0C49, 0)
                if self.fail_readback:
                    self.fail_readback = False
                    assert self.b.service() == READ
                    self.b.complete(0x0C48, 1)
        raise AssertionError("unexpected extra HCI work")


def replay(elf, speed):
    r = Radio(elf, speed)
    assert not r.b.service()
    assert snapshot(r, 4)[3] == 255 and not r.commands
    for target in (0, 1):
        r.commands.clear()
        with selected(r, 4, target) as result:
            assert r.mode == target
            # Exercise normal input in both measurement modes.
            r.b.receive(frame(7 + target))
            assert r.usb.complete(0x83)[1] == 8 + target
        assert result == {
            "before": 1,
            "during": target,
            "after_capture": target,
            "restored": 1,
        }
        expected = (
            [READ, WRITE + b"\0", READ, READ, WRITE + b"\1", READ]
            if target == 0
            else [READ, READ]
        )
        assert r.commands == expected
    try:
        with selected(r, 4, 0):
            raise KeyboardInterrupt
    except KeyboardInterrupt:
        assert r.mode == 1 and snapshot(r, 4)[2:4] == (DONE, 1)
    else:
        raise AssertionError("capture interrupt suppressed")
    r.fail_readback = True
    try:
        with selected(r, 4, 0):
            raise AssertionError("unverified mode entered the benchmark")
    except ValueError as exc:
        assert "0x01" in str(exc) and r.mode == 1
    # Credit starvation queues the command without blocking USB input.
    r.automatic = False
    b = r.b
    b.receive(bytes.fromhex("04 0e 03 00 00 00"))
    gen = snapshot(r, 4)[0]
    issue(r, 4, 0, gen)
    gen = (gen + 1) & 0xFFFFFFFF
    assert snapshot(r, 4)[:3] == (gen, 0, WRITE_QUEUED)
    assert not b.run("ds5_nano_afh_request", QUERY, gen)
    assert not b.service()
    b.receive(frame(9))
    assert r.usb.complete(0x83)[1] == 10
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    b.fifo_space = 2
    assert b.service() == WRITE[:2] and not b.service()
    b.fifo_space = 100
    assert b.service() == WRITE[2:] + b"\0"
    # A completion for another opcode must not release this transaction.
    b.complete(0x1405, 0, bytes(3))
    assert not b.service()
    b.complete(0x0C49, 0)
    assert b.service() == READ
    assert snapshot(r, 4)[2] == READ_SENT
    b.complete(0x0C48, 0, b"\x02")
    assert snapshot(r, 4)[2:] == (ERROR, 255, 255)
    # Request a restoration after the abandoned write has already left the
    # UART. Its delayed completion must not confirm the new transaction.
    issue(r, 4, 0, gen)
    gen += 1
    assert b.service() == WRITE + b"\x00"
    issue(r, 4, 4, gen)
    gen += 1
    assert not b.service()
    b.complete(0x0C49, 0)
    assert b.service() == WRITE + b"\x01"
    b.complete(0x0C49, 0)
    assert b.service() == READ
    b.complete(0x0C48, 0, b"\x01")
    assert snapshot(r, 4) == (gen, 1, DONE, 1, 0)
    # A status from another host invalidates the benchmark and must not be
    # overwritten by its old cleanup (compare-and-set generation).
    r.automatic = True
    try:
        with selected(r, 4, 0):
            other_gen = snapshot(r, 4)[0]
            issue(r, 4, 1, other_gen)
            r.pump()
    except ValueError as exc:
        assert "ownership lost" in str(exc)
    else:
        raise AssertionError("interleaved AFH transaction accepted")
    assert r.mode == 1
    r.automatic = False
    gen = snapshot(r, 4)[0]
    # Unknown command via Command Status, and a reset with work queued.
    issue(r, 4, QUERY, gen)
    gen += 1
    assert b.service() == READ
    b.receive(bytes.fromhex("04 0f 04 01 01 48 0c"))
    assert snapshot(r, 4)[2:] == (ERROR, 255, 1)
    assert not b.run("ds5_nano_afh_request", QUERY, gen - 1)
    issue(r, 4, 0, gen)
    b.run("link_clear")
    connect_peer(b)
    r.usb.tick(253)
    r.usb.tick(503)
    r.usb.enumerate()
    assert snapshot(r, 4)[2] == ERROR and not b.service()
    print(
        f"ARM {'HS' if speed else 'FS'}: AFH command bytes, read-back, restore, credits, faults and link reset passed"
    )


def recorder(elf):
    radio = Radio(elf, 2)
    with (
        tempfile.TemporaryDirectory() as work,
        patch.object(
            benchmark_macos, "nano_companion", lambda: nullcontext((radio, 4))
        ),
    ):
        args = SimpleNamespace(
            bridge="nano",
            afh="off",
            input_stages=True,
            directory=Path(work) / "capture",
        )

        def collect(args, stages):
            assert radio.mode == 0 and stages()[0][2] > 0
            args.directory.mkdir()
            return {"format": 1}

        def manifest(directory):
            assert radio.mode == 1
            return json.loads((directory / "run.json").read_text())

        with (
            patch.object(benchmark_macos, "collect", collect),
            patch.object(benchmark_macos, "report", manifest),
        ):
            result = benchmark_macos.record(args)
            assert result["afh_assessment"] == {
                "before": 1,
                "during": 0,
                "after_capture": 0,
                "restored": 1,
            }
        args.directory = Path(work) / "partial"

        def incomplete(args, stages):
            collect(args, stages)
            radio.fail_readback = True  # next write is the restoration
            return {"format": 1}

        with patch.object(benchmark_macos, "collect", incomplete):
            try:
                benchmark_macos.record(args)
            except ValueError as exc:
                assert "0x01" in str(exc)
            else:
                raise AssertionError("unverified restoration published")
        assert not (args.directory / "run.json").exists()
    print("Recorder persisted observed AFH settings only after verified restoration")


def boot(elf, mode, speed):
    r = Radio(elf, speed)
    assert snapshot(r, 4)[2:] == (DONE, mode, 0)
    assert r.commands == [WRITE + bytes([mode]), READ]
    # A later ACL session reuses the radio's existing setting. Another HCI
    # reset starts a fresh application of the selected boot policy.
    connect_peer(r.b)
    r.usb.tick(253)
    r.usb.tick(503)
    r.usb.enumerate()
    r.pump()
    assert r.commands == [WRITE + bytes([mode]), READ]
    r.b.complete(0x0C03, 0)
    r.pump()
    assert r.commands == [WRITE + bytes([mode]), READ] * 2
    r.b.complete(0x0C03, 0)
    assert r.b.service() == WRITE + bytes([mode])
    r.b.complete(0x0C49, 1)
    assert not r.b.service()
    assert snapshot(r, 4)[2:] == (ERROR, 255, 1)
    r.b.receive(frame(10))
    r.usb.tick(504)
    # A cached neutral USB transfer may precede the fresh report.
    values = []
    while 0x83 in r.usb.armed:
        values.append(r.usb.complete(0x83)[1])
    assert 11 in values
    print(
        f"ARM {'HS' if speed else 'FS'}: AFH={mode} set once per reset; unsupported controller kept forwarding"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("elf")
    p.add_argument("--boot", type=int, choices=(0, 1))
    args = p.parse_args()
    if args.boot is None:
        recorder(args.elf)
    for speed in (0, 2):
        if args.boot is None:
            replay(args.elf, speed)
        else:
            boot(args.elf, args.boot, speed)
