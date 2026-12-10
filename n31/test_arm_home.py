"""Replay the pinned PMU input driver with a healthy or stuck I2C STOP.

The model advances virtual time on timer reads, so durations describe the test
schedule, not Cortex-A5 execution time. GPIO and PMU traffic use ARM MMIO.
"""

import argparse
from struct import pack, unpack

from test_arm_mouse import connect_mouse
from test_arm_transport import STOP, TIMER, Board, sealed
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP

I2C = 0x3C900000
GPIO = 0x3CF00000
TRACE = 0x08300000
VIC = 0x38E00000


class HomeBus:
    def __init__(self, board, now=60_001):
        self.board = board
        self.now = now
        self.peak = 0
        self.clock_step = 2
        self.polling = False
        self.stuck = False
        self.stop = False
        self.con = self.mode = self.busy = 0
        self.level = 16
        self.events = {}
        self.reg = 7
        self.bytes_written = []
        self.operations = []
        cpu = board.cpu
        for addr, size in ((I2C, 4096), (GPIO, 4096), (TRACE, 16384), (VIC, 4096)):
            cpu.mem_map(addr, size)
        cpu.mem_write(GPIO + 0xA4, pack("<I", 3))
        cpu.mem_write(GPIO + 0x144, pack("<I", 64))
        cpu.hook_add(UC_HOOK_MEM_READ, self.time, begin=TIMER + 0x84, end=TIMER + 0x87)
        cpu.hook_add(UC_HOOK_MEM_READ, self.read, begin=I2C, end=I2C + 0x2F)
        cpu.hook_add(UC_HOOK_MEM_WRITE, self.write, begin=I2C, end=I2C + 0x2F)

    def time(self, cpu, access, addr, size, value, ctx):
        if not self.polling:
            return
        self.now += self.clock_step
        cpu.mem_write(addr, pack("<I", self.now & 0xFFFFFFFF))

    def write(self, cpu, access, addr, size, value, ctx):
        offset = addr - I2C
        if offset == 0:
            self.con = value
        elif offset == 4:
            self.mode = value
            self.stop = bool(self.con & 0x2000 and value in (0x90, 0xD0))
            self.busy = bool(value & 0x20 or (self.stop and self.stuck))
            if self.stop and self.bytes_written:
                reg, *data = self.bytes_written
                self.reg = reg
                if data:
                    self.events[reg] = self.events.get(reg, 0) & ~data[0]
                self.bytes_written.clear()
        elif offset == 12 and self.mode == 0xF0:
            self.bytes_written.append(value)

    def read(self, cpu, access, addr, size, value, ctx):
        offset = addr - I2C
        if offset == 4:
            value = (self.mode & ~0x20) | (0x20 if self.busy else 0)
        elif offset == 0x20:
            value = 0x100 | (0x2000 if self.stop and not self.stuck else 0)
        elif offset == 12 and self.mode == 0xB0:
            self.operations.append(self.reg)
            value = self.level if self.reg == 7 else self.events.get(self.reg, 0)
        else:
            return
        cpu.mem_write(addr, value.to_bytes(size, "little"))

    def poll(self):
        start = self.now
        self.polling = True
        edges = self.board.run("input_poll", budget=4_000_000)
        self.polling = False
        self.peak = max(self.peak, self.now - start)
        return edges

    def word(self, name):
        return unpack("<I", self.board.cpu.mem_read(self.board.symbols[name], 4))[0]


def stalled(elf, sliced):
    b = Board(elf)
    bus = HomeBus(b)
    if sliced:
        b.run("n31_home_enable")
    bus.stuck = True
    edges = bus.poll()
    if sliced:
        assert b.run("n31_home_busy")
        b.cpu.mem_write(GPIO + 0xA4, pack("<I", 0))
        assert bus.poll() == 9 and b.run("input_held") == 6
        b.cpu.mem_write(GPIO + 0xA4, pack("<I", 3))
        assert not bus.poll() and b.run("input_held") == 0
        while b.run("n31_home_busy"):
            assert bus.now < 500_000, "PMU retries did not finish"
            bus.now += 32
            assert not bus.poll()
    if sliced:
        bus.clock_step = 0
        bus.now += 61_000
        for _ in range(3):
            assert not bus.poll() and b.run("n31_home_busy")
    assert not edges and bus.word("input_i2c_n") == (3 if sliced else 2)
    assert unpack("<4I", b.cpu.mem_read(b.symbols["input_debug"], 16))[3] == 1
    assert bus.peak < 180 if sliced else bus.peak >= 200_000
    print(
        f"{'Sliced' if sliced else 'Baseline'}: two stuck STOPs, "
        f"longest input_poll {bus.peak} virtual us"
    )
    if sliced:
        bus.polling, bus.clock_step, bus.stuck = True, 2, False
        b.run("n31_home_finish")
        assert not b.run("n31_home_busy") and not bus.busy
    return bus.peak


def buttons(elf):
    b = Board(elf)
    bus = HomeBus(b, now=0xFFFF0000)
    b.run("n31_home_enable")
    bus.events = {1: 7, 3: 1}
    b.cpu.mem_write(GPIO + 0x144, pack("<I", 0))
    for level, delta, event, held in [
        (16, 0, 0, 0),
        (0, 61000, 0, 0),
        (0, 21000, 1, 1),
        (16, 61000, 0, 1),
        (16, 21000, 0, 0),
    ]:
        bus.now += delta
        bus.level = level
        edges = bus.poll()
        while b.run("n31_home_busy"):
            bus.now += 10
            edges |= bus.poll()
        assert edges == event and b.run("input_held") == held
    assert bus.operations == [7, 1, 2, 3, 4, 7, 7, 7, 7]
    assert not any(bus.events.values())
    print(
        f"Home press/release debounce, PMU event acknowledgement and timer wrap passed; "
        f"longest input_poll {bus.peak} virtual us"
    )


def main_loop(elf):
    # Feed the real kernel_main loop a configured USB device and controller.
    # Model LCD scanout, retaining the actual rendering, and stop at each
    # loop boundary so the host can consume real TinyUSB transfers.
    b, usb = connect_mouse(elf, 2)
    # Mount enqueues the controller state seeded by connect_mouse before
    # the timed reports below. Verify it at both USB entry points.
    assert usb.complete(0x83) == usb.control(0xa1, 1, 0x0101, 0, 64)
    c = b.cpu
    c.mem_map(0x08400000, 4096)  # Empty boot asset directory.
    bus = HomeBus(b, now=1_000_000)
    bus.stuck = bus.polling = True
    base = 0x38400000
    c.mem_map(base, 4096)
    c.mem_write(base + 0x44, pack("<4I", 0x264, 0x228F60D0, 0x082000E8, 0x1BF08030))
    c.mem_write(b.symbols["usb"] + 12, pack("<4I", 1, 0, 0, 15))
    radio_started = []
    buffers = (0x08200000, 0x08280000)
    c.mem_map(buffers[0], 0x100000)
    frames = []

    def flip():
        back = bus.word("fb")
        c.mem_write(b.symbols["dirty"], b"\x00")
        c.mem_write(
            b.symbols["fb"],
            pack("<I", buffers[1] if back == buffers[0] else buffers[0]),
        )

    def hook(cpu, address, size, name):
        if name == "lcd_init":
            c.mem_write(b.symbols["fb"], pack("<I", buffers[1]))
        elif name == "lcd_flush":
            flip()
        if name in ("lcd_service", "reset_stockos", "bt_start"):
            if name == "lcd_service" and c.mem_read(b.symbols["dirty"], 1)[0]:
                frames.append(bus.now)
                flip()
            if name == "bt_start":
                assert bus.word("home_worker") == 0
                radio_started.append(True)
            cpu.emu_stop()
            return
        if name == "delay_us" and cpu.reg_read(UC_ARM_REG_R0) != 250000:
            return
        cpu.reg_write(UC_ARM_REG_R0, int(name == "tusb_rhport_init"))
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    for name in (
        "mmu_init",
        "input_init",
        "lcd_init",
        "lcd_flush",
        "touch_start",
        "touch_poll",
        "power_service",
        "power_shutdown",
        "power_set_charge_limit",
        "usb_probe",
        "delay_us",
        "tusb_rhport_init",
        "lcd_service",
        "bt_start",
        "reset_stockos",
    ):
        addr = b.symbols[name] & ~1
        c.hook_add(UC_HOOK_CODE, hook, name, begin=addr, end=addr)
    c.ctl_flush_tb()
    c.reg_write(UC_ARM_REG_SP, STOP - 0x20000)
    pc = b.symbols["kernel_main"]
    samples = 0
    for ms in range(400):
        bus.now = 1_000_000 + ms * 1000
        if ms % 4 == 0:
            report = bytearray(75)
            report[:3] = bytes([0xA1, 0x31, 0])
            report[30:34] = pack("<I", ms + 1)
            report[35:39] = pack(
                "<I", 7 | ((100 + 12 * ((ms // 4) % 2)) << 8) | (100 << 20)
            )
            report[39] = 128
            data = sealed(report)
            b.rx.extend(
                bytes([2]) + pack("<4H", 0x2011, len(data) + 4, len(data), 0x42) + data
            )
        c.emu_start(pc | 1, STOP, count=60_000_000 if ms == 0 else 2_000_000)
        assert c.reg_read(UC_ARM_REG_PC) == b.symbols["lcd_service"] & ~1 and not b.rx
        pc = c.reg_read(UC_ARM_REG_LR)
        regs = c.context_save()
        if ms % 4 == 0:
            pad = usb.complete(0x83)
            assert int.from_bytes(pad[28:32], "little") == ms + 1
            if ms:
                mouse = usb.complete(0x85)
                assert mouse[0] == 3 and bool(mouse[2] & 0x80) == (ms % 8 == 0)
            samples += 1
        c.context_restore(regs)
    assert frames and samples == 100 and bus.word("input_i2c_n") >= 4
    # Drive the active-low volume GPIO through the real foreground loop.
    # A chord takes effect on release; single-button taps and holding the
    # chord do not tear down a controller that is delivering input.
    b.take()
    b.rx.extend(bytes.fromhex("04 0e 03 01 00 00"))
    for level, released in ((1,False),(3,False),(0,False),(0,False),(3,True)):
        c.mem_write(GPIO + 0xA4, pack("<I", level))
        bus.now += 1000
        c.emu_start(pc | 1, STOP, count=60_000_000 if ms == 0 else 2_000_000)
        assert c.reg_read(UC_ARM_REG_PC) == b.symbols["lcd_service"] & ~1
        pc = c.reg_read(UC_ARM_REG_LR)
        wire = b.take()
        if released:
            assert wire == bytes.fromhex("01 06 04 03 11 00 13")
        else:
            assert bus.word("bt") == 10 and not wire
    assert bus.word("bt") != 10
    b.rx.extend(bytes.fromhex("04 0f 04 00 01 06 04 04 05 04 00 11 00 16"))
    bus.now += 1000
    c.emu_start(pc | 1, STOP, count=2_000_000)
    assert c.reg_read(UC_ARM_REG_PC) == b.symbols["lcd_service"] & ~1
    pc = c.reg_read(UC_ARM_REG_LR)
    assert b.take() == bytes.fromhex("01 01 04 05 33 8b 9e 08 00")
    # Switch to a pending radio start. It must yield the shared PMU to the
    # existing Home job, then proceed immediately once the job releases it.
    for _ in range(40):
        if bus.word("home_worker"):
            break
        bus.now += 1000
        c.emu_start(pc | 1, STOP, count=2000000)
        pc = c.reg_read(UC_ARM_REG_LR)
    assert bus.word("home_worker")
    c.mem_write(b.symbols["bt"], pack("<I", 0))
    for _ in range(500):
        bus.now += 1000
        c.emu_start(pc | 1, STOP, count=2000000)
        if radio_started:
            break
        assert c.reg_read(UC_ARM_REG_PC) == b.symbols["lcd_service"] & ~1
        pc = c.reg_read(UC_ARM_REG_LR)
    assert radio_started
    print(
        "ARM kernel_main: 100 ordered pad inputs and 99 mouse reports under stuck PMU; "
        "volume GPIO chord started inquiry; Bluetooth startup waited for bus release"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--baseline")
    args = parser.parse_args()
    if args.baseline:
        stalled(args.baseline, False)
    stalled(args.elf, True)
    buttons(args.elf)
    main_loop(args.elf)
