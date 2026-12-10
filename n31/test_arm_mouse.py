"""Exercise the compiled NanoOS H4, HID, TinyUSB and mouse paths together.

A host model completes USB transfers at the device-controller driver boundary.
The existing UART model supplies synthetic controller data. No physical I/O.
"""

import argparse
from struct import pack

from test_arm_transport import SCRATCH, TIMER, Board, connect_peer, exercise, negotiate, sealed
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
)


class USBHost:
    def __init__(self, b, speed, *, initialized=False):
        self.b, self.speed = b, speed
        self.armed = {}
        self.opened = {}
        self.attached = True
        self.reject_mouse = False
        for name in (
            "init",
            "connect",
            "disconnect",
            "edpt_open",
            "edpt_xfer",
            "edpt_iso_alloc",
            "edpt_iso_activate",
            "edpt_close_all",
            "edpt_stall",
        ):
            addr = b.symbols["dcd_" + name] & ~1
            b.cpu.hook_add(UC_HOOK_CODE, self.dcd, name, begin=addr, end=addr)
        b.cpu.ctl_flush_tb()
        if not initialized:
            assert b.run("tud_rhport_init", 0, SCRATCH)

    def dcd(self, cpu, address, size, name):
        ep, ptr, n = (
            cpu.reg_read(r) for r in (UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)
        )
        ok = True
        if name == "edpt_open":
            desc = bytes(cpu.mem_read(ep, 7))
            self.opened[desc[2]] = desc
        elif name == "edpt_xfer":
            assert ep not in self.armed
            if self.reject_mouse and ep == 0x85:
                self.reject_mouse = False
                ok = False
            else:
                self.armed[ep] = ptr, n
        elif name == "edpt_stall":
            raise AssertionError(f"unexpected endpoint stall {ep:#x}")
        elif name == "disconnect":
            self.attached = False
        elif name == "connect":
            self.attached = True
        elif name == "edpt_iso_activate":
            self.armed.pop(cpu.mem_read(ep + 2, 1)[0], None)
        cpu.reg_write(UC_ARM_REG_R0, int(ok))
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    def event(self, code, body):
        self.b.cpu.mem_write(SCRATCH, pack("<BBxx", 0, code) + body.ljust(8, b"\x00"))
        self.b.run("dcd_event_handler", SCRATCH, 0)
        self.b.run("tud_task_ext", 0, 0)

    def complete(self, ep, data=None):
        addr, size = self.armed.pop(ep)
        if data is not None:
            assert len(data) <= size
            size = len(data)
            if size:
                self.b.cpu.mem_write(addr, data)
        received = bytes(self.b.cpu.mem_read(addr, size)) if size else b""
        self.event(7, pack("<BBxxI", ep, 0, size))
        return received

    def control(self, kind, req, value, index, length, data=b""):
        self.event(6, pack("<BBHHH", kind, req, value, index, length))
        if kind & 0x80:
            result = bytearray()
            while 0x80 in self.armed:
                result.extend(self.complete(0x80))
            self.complete(0, b"")
            return bytes(result)
        if length:
            assert len(data) == length
            self.complete(0, data)
        assert self.complete(0x80) == b""

    def enumerate(self):
        assert self.attached
        self.armed.clear()
        self.opened.clear()
        self.event(1, pack("<I", self.speed))
        dev = self.control(0x80, 6, 0x0100, 0, 18)
        cfg = self.control(0x80, 6, 0x0200, 0, 320)
        assert len(cfg) == int.from_bytes(cfg[2:4], "little")
        self.control(0, 9, 1, 0, 0)
        return int.from_bytes(dev[8:12], "little"), cfg[4]

    def tick(self, ms):
        b = self.b
        b.cpu.mem_write(TIMER + 0x84, pack("<I", ms * 1000))
        b.run("gamepad_update", 0)

    def touch(self, ms, x, y, pad=0, status=0, *, touching=True):
        b = self.b
        b.cpu.mem_write(TIMER + 0x84, pack("<I", ms * 1000))
        state = bytearray(75)
        state[:3] = b"\xa1\x31\x00"
        state[30:34] = pack("<I", ms)
        state[12] = pad
        state[35:39] = pack("<I", 7 | (0 if touching else 0x80) | (x << 8) | (y << 20))
        state[39] = 128
        state[56] = status
        b.l2cap(0x42, sealed(state))


def connect_mouse(elf, speed, wake_keyboard=False, edge=False):
    b = Board(elf)
    usb = USBHost(b, speed)
    assert usb.enumerate() == (0x4002CAFE, 1)
    negotiate(b, 15, 0, 0)
    if edge:
        connect_peer(b, edge=True)
    else:
        exercise(b)
    identity = 0x0DF2054C if edge else 0x0CE6054C
    usb.tick(1)
    assert not usb.attached
    usb.tick(251)
    assert usb.enumerate() == (identity, 5)
    config = bytearray(usb.control(0xA1, 1, 0x03F7, 0, 32))
    config[0] = 1
    config[1 + 17] = int(wake_keyboard)
    config[1 + 25] = 2  # Exclusive; keep the shipped speed=10 and acceleration=3.
    usb.control(0x21, 9, 0x03F6, 0, 33, bytes([0xF6]) + config)
    usb.control(0x21, 9, 0x03F6, 0, 2, b"\xf6\x03")
    usb.tick(252)
    assert not usb.attached
    usb.tick(502)
    assert usb.enumerate() == (identity, 6 + int(wake_keyboard))
    assert usb.opened[0x85][4:] == bytes([8, 0, 4 if speed == 2 else 1])
    return b, usb


def failed_transfer(usb, ep):
    ptr, size = usb.armed.pop(ep)
    before = bytes(usb.b.cpu.mem_read(ptr, size))
    usb.event(7, pack("<BBxxI", ep, 1, 0))
    return before


def replay_untouched(elf, speed):
    _, usb = connect_mouse(elf, speed)
    ep = 0x85
    neutral = bytes([3, 0, 0, 0, 0, 0])
    left = bytes([3, 1, 0, 0, 0, 0])
    for ms in range(504, 520):
        usb.touch(ms, 0, 0, touching=False)
        assert ep not in usb.armed
    # A stationary touch followed by lift still queues a tap. An untouched
    # input exactly 20 ms later must service its release without a game tick.
    usb.touch(520, 100, 100)
    usb.touch(524, 100, 100, touching=False)
    assert usb.complete(ep) == left
    usb.touch(543, 0, 0, touching=False)
    assert ep not in usb.armed
    usb.touch(544, 0, 0, touching=False)
    assert usb.complete(ep) == neutral
    usb.touch(548, 0, 0, 2, touching=False)
    assert failed_transfer(usb, ep) == left
    usb.touch(552, 0, 0, touching=False)
    assert usb.complete(ep) == left
    usb.touch(556, 0, 0, touching=False)
    assert usb.complete(ep) == neutral
    usb.control(0x21, 10, 0x0100, 5, 0)  # pointer collection, four ms HID idle
    usb.touch(560, 0, 0, touching=False)
    assert usb.complete(ep) == neutral
    usb.touch(561, 0, 0, touching=False)
    assert ep not in usb.armed


def reconnect_click(elf, speed, edge, held_before_mount):
    board, usb = connect_mouse(elf, speed, edge=edge)
    pointer = 0x85
    down = bytes([3, 1, 0, 0, 0, 0])
    up = bytes([3, 0, 0, 0, 0, 0])
    usb.touch(503, 100, 100, 2)
    assert usb.complete(pointer) == down
    # Replace a controller while it is still physically holding the pad.
    connect_peer(board, edge=not edge)
    usb.tick(504)
    assert not usb.attached
    if held_before_mount:
        usb.touch(510, 100, 100, 2)
    usb.tick(754)
    assert usb.enumerate()[0] == (0x0CE6054C if edge else 0x0DF2054C)
    assert usb.control(0xa1, 1, 0x0103, 5, 6) == up
    usb.touch(755, 100, 100, 2)
    if held_before_mount:
        # Repeating a press already seen before USB attached is not a new click.
        assert pointer not in usb.armed
        usb.touch(756, 100, 100, 0)
        usb.touch(757, 100, 100, 2)
    assert pointer in usb.armed, "old controller suppressed the new controller's first click"
    assert usb.complete(pointer) == down
    usb.touch(758, 100, 100, 0)
    assert usb.complete(pointer) == up


def replay_failed_input(elf, speed):
    _, usb = connect_mouse(elf, speed)
    ep = 0x85
    usb.touch(504, 100, 100)
    usb.touch(508, 104, 100, 2)
    press = failed_transfer(usb, ep)
    assert press[:2] == b"\x03\x01" and press[2] > 0
    usb.touch(512, 104, 100, 0)
    assert failed_transfer(usb, ep) == press, "a newer release displaced a failed mouse press"
    usb.tick(513)
    assert usb.complete(ep) == press
    usb.tick(514)
    release = failed_transfer(usb, ep)
    assert release == bytes([3, 0, 0, 0, 0, 0])
    usb.tick(515)
    assert usb.complete(ep) == release
    usb.tick(516)
    assert ep not in usb.armed
    # A release carrying motion was submitted before suspend. A failed
    # completion after resume still owes button-up, but no pre-sleep motion.
    usb.touch(520, 104, 100, 2)
    assert usb.complete(ep)[1] == 1
    usb.touch(524, 112, 100, 0)
    usb.event(4, b"")
    usb.event(5, b"")
    old = failed_transfer(usb, ep)
    assert old[1] == 0 and old[2] > 0
    usb.tick(525)
    assert usb.complete(ep) == release
    usb.tick(526)
    assert ep not in usb.armed
    print(f"ARM {'HS' if speed == 2 else 'FS'}: failed mouse press, motion and release, including resume, passed")


def replay(elf, speed):
    _, usb = connect_mouse(elf, speed)
    # exercise() seeded a valid input before USB re-enumeration. Mount
    # stages that held state immediately, ahead of the first gesture below.
    assert usb.complete(0x83) == usb.control(0xa1, 1, 0x0101, 0, 64)
    usb.touch(504, 100, 100)
    usb.touch(508, 103, 104)  # length 5 -> gain 1.0625 at acceleration 3.
    assert usb.complete(0x85) == bytes([3, 0, 3, 4, 0, 0])
    usb.reject_mouse = True
    usb.touch(512, 106, 108, 2)
    assert 0x85 not in usb.armed and not usb.reject_mouse
    usb.tick(513)
    assert usb.complete(0x85) == bytes([3, 1, 3, 4, 0, 0])
    report = usb.complete(0x83)
    assert (
        len(report) == 64
        and report[0] == 1
        and int.from_bytes(report[28:32], "little") == 504
        and report[33] == 135
        and not report[10] & 2
    )
    # 508 and 512 arrived while 504 occupied the gamepad endpoint.
    assert int.from_bytes(usb.complete(0x83)[28:32], "little") == 512
    assert 0x83 not in usb.armed
    usb.touch(516, 106, 108)
    assert usb.complete(0x85) == bytes([3, 0, 0, 0, 0, 0])
    assert int.from_bytes(usb.complete(0x83)[28:32], "little") == 516
    # At each 4 ms synthetic Bluetooth arrival, service a 1 ms host. Measure
    # actual ordered event delivery, without translating model time to latency.
    for i in range(512):
        ms = 520 + 4 * i
        x = 106 + (i % 2) * 12
        usb.touch(ms, x, 108)
        usb.tick(ms)
        pad = usb.complete(0x83)
        assert pad[33] == 135 and pad[34] == x and not pad[10] & 2
        if i:
            mouse = usb.complete(0x85)
            dx = int.from_bytes(mouse[2:3], "little", signed=True)
            assert (
                mouse[:2] == b"\x03\x00"
                and (dx > 0) == bool(i % 2)
                and abs(dx) in (13, 14)
            )
        for j in range(1, 4):
            usb.tick(ms + j)
            assert 0x83 not in usb.armed and 0x85 not in usb.armed
    print(
        f"ARM {'HS' if speed == 2 else 'FS'}: complete USB re-enumeration, rejected mouse transfer retry, "
        "exclusive filtering and 512 ordered H4 gamepad inputs with concurrent mouse passed"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        replay(args.elf, speed)
        replay_failed_input(args.elf, speed)
        replay_untouched(args.elf, speed)
        for edge in (False, True):
            for held in (False, True):
                reconnect_click(args.elf, speed, edge, held)
