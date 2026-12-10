"""Check queued button transitions at the compiled DWC2 transmit FIFO."""
import argparse
from struct import pack

from unicorn.arm_const import UC_ARM_REG_R1

from test_arm_dwc2_fifo import Controller, DAINT, GINTSTS
from test_arm_input_dispatch import attach_poll_mode
from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import TIMER, connect_peer


class GamepadHost(USBHost):
    def __init__(self, elf, speed):
        self.dwc = Controller(elf)
        self.dwc.ep, self.dwc.reg = 3, 0x960
        super().__init__(self.dwc.board, speed)

    def enumerate(self):
        self.dwc.staged.clear()
        self.dwc.set(self.dwc.reg + 0x18, 16)
        return super().enumerate()

    def dcd(self, cpu, addr, size, name):
        arg = cpu.reg_read(UC_ARM_REG_R1)
        if name == "edpt_xfer" and arg == 0x83:
            assert not self.dwc.staged
            return  # run the firmware's endpoint driver
        if name == "edpt_open" and cpu.mem_read(arg+2, 1)[0] == 0x83:
            self.opened[0x83] = bytes(cpu.mem_read(arg, 7))
            return
        super().dcd(cpu, addr, size, name)

    def take(self):
        c = self.dwc
        data = bytes(c.staged)
        assert len(data) == 64 and data[0] == 1
        c.staged.clear()
        c.set(c.reg + 0x18, 16)
        c.set(c.reg, c.get(c.reg) & ~(1 << 31))
        c.set(c.reg + 0x10, 0)
        c.set(c.reg + 8, 1)
        c.set(DAINT, 1 << c.ep)
        c.set(GINTSTS, 1 << 18)
        self.b.run("dcd_int_handler", 0)
        self.b.run("tud_task_ext", 0, 0)
        return data


def mount_input(elf, speed, mode, edge):
    host = GamepadHost(elf, speed)
    attach_poll_mode(host, mode)
    # The replacement controller already holds triangle before SET_CONFIGURATION.
    # Release it after configuration, before the next foreground poll.
    connect_peer(host.b, edge=edge)
    host.tick(503)
    host.tick(753)
    host.b.receive(frame(51, buttons=0x88, no_contacts=True))
    standard, edge_id = 0x0ce6054c, 0x0df2054c
    assert host.enumerate()[0] == (edge_id if edge else standard)
    host.b.receive(frame(52, buttons=8, no_contacts=True))
    assert host.dwc.staged, "first held input was not staged on USB mount"
    first = host.take()
    assert (first[1], first[8]) == (52, 0x88), "release overtook the first held input"
    second = host.take()
    assert (second[1], second[8]) == (53, 8)

    # A new peer without a valid report has no old state to publish.
    host.b.receive(frame(53, buttons=0x88, no_contacts=True))
    connect_peer(host.b, edge=not edge)
    host.tick(754)
    host.tick(1004)
    assert host.enumerate()[0] == (standard if edge else edge_id) and not host.dwc.staged
    host.tick(1005)
    neutral = host.take()
    assert neutral[1:5] == bytes([128]*4) and neutral[8] == 8


def verify(elf, speed, mode, previous):
    host = GamepadHost(elf, speed)
    attach_poll_mode(host, mode)
    interval = host.opened[0x83][6]
    interval_us = (1 << (interval-1))*125 if speed == 2 else interval*1000
    assert interval_us == (4000, 2000, 1000, 1000)[mode]
    host.b.run("ds5_link_mtu", 548)
    host.control(1, 11, 1, 2, 0)
    host.control(1, 11, 1, 3, 0)
    now = 503
    host.tick(now)
    host.take()

    waits = audio_slots = 0
    for first in range(30, 94, 4):
        host.b.receive(frame(first, buttons=8))
        host.tick(now)
        host.b.receive(frame(first+1, buttons=0x88) + frame(first+2, buttons=8)
                       + frame(first+3, buttons=8))
        for x, buttons in ((first+1, 8), (first+2, 0x88), (first+4, 8)):
            if not host.dwc.staged:
                # Record dependency on gamepad_update, then allow it to run
                # so the comparison also checks the previous build's data.
                waits += 1
                host.tick(now)
            for _ in range(interval_us // 1000):
                now += 1
                host.b.cpu.mem_write(TIMER + 0x84, pack("<I", now*1000))
                host.complete(2, bytes(384))
                assert len(host.complete(0x81)) == 192
                audio_slots += 1
            report = host.take()
            assert (report[1], report[8]) == (x, buttons)
        assert not host.dwc.staged
    assert waits == (32 if previous and mode != 3 else 0), (mode, waits)

    # A fixed-mode transfer containing only motion can still be superseded
    # before the foreground sends it. An unchanged held state repeats normally.
    if mode != 3:
        host.b.receive(frame(100, buttons=8))
        host.tick(now)
        host.b.receive(frame(101, buttons=8))
        assert host.take()[1] == 101 and not host.dwc.staged
        host.b.receive(frame(102, buttons=8))
        host.tick(now+1)
        assert host.take()[1] == 103
        host.tick(now+2)
        assert host.take()[1] == 103
    print(f"{'FS' if speed == 0 else 'HS'} mode {mode}: 32 ordered button transitions; "
          f"{waits} required an extra foreground update, {audio_slots} duplex audio slots")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--previous", action="store_true", help="check the fixed-mode behavior before completion handoff")
    args = parser.parse_args()
    for speed in (0, 2):
        for mode in range(4):
            verify(args.elf, speed, mode, args.previous)
            if not args.previous:
                for edge in (False, True):
                    mount_input(args.elf, speed, mode, edge)
