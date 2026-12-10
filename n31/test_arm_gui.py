"""N31_GUI: the settings screen in the linked ARM kernel.

Boots ui_kernel_boot() with a ds5-gui.bin asset, draws the first frame into
two modelled LCD buffers, then taps the Triggers page and checks that the
change reaches the bridge, that a sealed copy lands in every DRAM hand-over
window and how many instructions one ui_service() call takes at most.
"""
import argparse
from struct import pack, unpack, unpack_from
from zlib import crc32

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0

from test_arm_transport import Board, SCRATCH, TIMER, connect_peer, negotiate

W, H = 432, 240
FB = (0x08200000, 0x08200000 + W * H * 4)
SLOTS = (0x0af60000, 0x0acb0000, 0x0a0d0000, 0x0a300000, 0x0ba00000, 0x0be60000)
C_SIDE, C_ACCENT, C_BG = 0xff151b21, 0xff2f7fe8, 0xff0e1318
PAD = bytes.fromhex("36 35 34 33 32 31")    # remembered pad, HCI byte order
NEW = bytes.fromhex("26 25 24 23 22 21")    # a pad paired in this session


def store(boot, rgb, preset, serial, pad=bytes(6), signal_db=0, screen_timeout=3, charge_limit=0, *, version=2):
    body = (
        pack("<IHHI", 0x31475344, 152, version, serial)
        + boot
        + bytes(rgb)
        + bytes([preset])
        + pad
        + (bytes(4) if version == 1 else bytes([signal_db, screen_timeout, charge_limit, 0]))
    )
    return body + pack("<I", crc32(body))


def npak(name, data):
    entry = name.encode().ljust(32, b"\0") + pack("<8I", 4096, len(data), 4096, crc32(data), 1, 0, 0, 0)
    return (b"NPAK" + pack("<3I", 1, 1, 4096) + entry).ljust(4096, b"\0") + data.ljust(4096, b"\0")


class Screen:
    def __init__(self, b):
        self.b, self.back, self.presents, self.us, self.instr = b, 0, 0, 0, 0
        c = b.cpu
        c.mem_map(0x08200000, 0x100000)
        c.mem_map(0x0a000000, 0x2000000)
        c.mem_map(b.symbols["__asset_base"], b.symbols["__asset_max"])
        self.stub("lcd_back", lambda: FB[self.back])
        self.stub("lcd_ready", lambda: 1)
        self.stub("lcd_present", self.present)
        self.stub("touch_start", lambda: 0)
        self.stub("touch_poll", lambda: 0)
        c.hook_add(UC_HOOK_MEM_READ, self.clock, begin=TIMER + 0x84, end=TIMER + 0x87)

    def stub(self, name, result):
        def hook(cpu, addr, size, user):
            cpu.reg_write(UC_ARM_REG_R0, result() & 0xffffffff)
            cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
        addr = self.b.symbols[name] & ~1
        self.b.cpu.hook_add(UC_HOOK_CODE, hook, begin=addr, end=addr)

    def present(self):
        self.presents += 1
        self.back ^= 1
        return 0

    def clock(self, cpu, access, address, size, value, user):
        # each read takes 1 us; while instructions are counted, 200 more of
        # them take another (a slow guess for the Cortex-A5)
        self.us += 1
        cpu.mem_write(address, pack("<I", (self.us + self.instr // 200) & 0xffffffff))

    def pixel(self, x, y, buffer=None):
        base = FB[self.back ^ 1 if buffer is None else buffer]
        return unpack("<I", self.b.cpu.mem_read(base + (x * H + H - 1 - y) * 4, 4))[0]

    def touch(self, x, y, state):
        self.b.cpu.mem_write(self.b.symbols["touch"], pack("<iiI", x, y, state))


def adopt(elf):
    """A pad paired in this session becomes the remembered one."""
    b = Board(elf)
    s = Screen(b)
    c, sym = b.cpu, b.symbols
    b.run("ds5_usb_boot_snapshot", SCRATCH)
    boot = bytes(c.mem_read(SCRATCH, 122))
    c.mem_write(sym["__asset_base"], npak("ds5-gui.bin", store(boot, (0xb6, 0, 0), 0, 7)))
    b.run("ui_kernel_boot", budget=2000000)
    b.run("ui_start", budget=60000000)
    negotiate(b, 15, 0, 0)
    c.mem_write(sym["bt"] + 12, NEW)
    connect_peer(b)
    for step in (1100000, 1200000):
        s.us += step
        for _ in range(200):
            b.run("ui_service", 6, 0, budget=5000000)
            s.us += 40
    assert bytes(c.mem_read(sym["cfg_addr"], 6)) == NEW
    for slot in SLOTS:
        raw = bytes(c.mem_read(slot, 152))
        assert unpack_from("<I", raw, 8)[0] == 8 and raw[138:144] == NEW
        assert crc32(raw[:148]) == unpack_from("<I", raw, 148)[0]


def upgrade(elf):
    b = Board(elf)
    Screen(b)
    c, sym = b.cpu, b.symbols
    b.run("ds5_usb_boot_snapshot", SCRATCH)
    boot = bytearray(c.mem_read(SCRATCH, 122))
    boot[16] = 1  # speaker rather than automatic routing
    boot[19] = 1  # lock game volume
    data = store(boot, (0x20, 0x60, 0xff), 3, 41, PAD, version=1)
    c.mem_write(sym["__asset_base"], npak("ds5-gui.bin", data))
    b.run("ui_kernel_boot", budget=2000000)
    assert bytes(c.mem_read(b.run("ds5_link_config"), 31)) == boot[:31]
    assert bytes(c.mem_read(sym["cfg_addr"], 6)) == PAD
    b.run("uib_load", SCRATCH)
    b.run("uib_save", SCRATCH, 0)
    raw = bytes(c.mem_read(SLOTS[0], 152))
    assert unpack_from("<IHHI", raw) == (0x31475344, 152, 2, 42)
    assert raw[12:134] == boot and raw[138:147] == PAD + bytes((0, 3, 0))
    assert crc32(raw[:148]) == unpack_from("<I", raw, 148)[0]
    print("ARM: v1 speaker route, volume lock and paired pad restored; v2 save uses new settings defaults")


def host_writes(elf):
    """A save keeps what a USB host wrote; only an edit left unqueued at exit
    comes from the screen's copy."""
    b = Board(elf)
    Screen(b)
    c, sym = b.cpu, b.symbols
    b.run("ds5_usb_boot_snapshot", SCRATCH)
    boot = bytes(c.mem_read(SCRATCH, 122))
    c.mem_write(sym["__asset_base"], npak("ds5-gui.bin", store(boot, (0xb6, 0, 0), 0, 7)))
    b.run("ui_kernel_boot", budget=2000000)
    b.run("uib_load", SCRATCH)  # the screen's copy, taken when it starts
    screen = bytes(c.mem_read(SCRATCH, 31))
    host = SCRATCH + 0x400
    config = bytearray(c.mem_read(b.run("ds5_link_config"), 31))
    config[18] = 4  # trigger reduction, as the 0x03f6 config command sets it
    c.mem_write(host, bytes(config))
    assert b.run("ds5_link_try_config_update", host, 31) == 1
    remap = bytearray(range(28))
    remap[11] = 12  # as a 0x03fa remap write
    c.mem_write(host + 0x40, bytes(remap))
    b.run("ds5_usb_apply_panel_map", host + 0x40)
    b.run("uib_save", SCRATCH, 0)
    raw = bytes(c.mem_read(SLOTS[0], 152))
    assert raw[12:43] == config and raw[43:71] == remap
    edited = bytearray(screen)
    edited[18] = 7
    c.mem_write(SCRATCH, bytes(edited))
    b.run("uib_save", SCRATCH, 1)
    raw = bytes(c.mem_read(SLOTS[0], 152))
    assert raw[12:43] == edited and raw[43:71] == remap
    assert crc32(raw[:148]) == unpack_from("<I", raw, 148)[0]
    print("ARM: host-written config and remap saved; an unqueued screen edit wins only for config")


def run(elf, png):
    b = Board(elf)
    s = Screen(b)
    c, sym = b.cpu, b.symbols
    b.run("ds5_usb_boot_snapshot", SCRATCH)
    boot = bytearray(c.mem_read(SCRATCH, 122))
    boot[10] = 1                  # poll 500 Hz
    boot[18] = 7                  # trigger reduction
    boot[31 + 11] = 10            # Triangle sends Circle
    c.mem_write(sym["__asset_base"], npak("ds5-gui.bin", store(bytes(boot), (0x20, 0x60, 0xff), 3, 41, PAD, 1, 2, 1)))
    b.run("ui_kernel_boot", budget=2000000)
    config = c.mem_read(b.run("ds5_link_config"), 31)
    assert config[10] == 1 and config[18] == 7
    b.run("ds5_usb_remap_read", SCRATCH)
    assert c.mem_read(SCRATCH + 11, 1)[0] == 10
    assert unpack("<I", c.mem_read(sym["panel_rgb"], 4))[0] == 0x2060ff
    assert unpack("<I", c.mem_read(sym["panel_preset"], 4))[0] == 3
    assert bytes(c.mem_read(sym["cfg_addr"], 6)) == PAD

    b.run("ui_start", budget=60000000)
    assert s.presents == 1
    assert s.pixel(2, 20) == C_ACCENT and s.pixel(2, 100) == C_SIDE and s.pixel(200, 235) == C_BG

    counts, calls = [0], []

    def count(cpu, addr, size, user):
        counts[0] += 1
        s.instr += 1
    hook = c.hook_add(UC_HOOK_CODE, count)

    def service(n, link=1):
        for _ in range(n):
            counts[0] = 0
            b.run("ui_service", link, 0, budget=5000000)
            calls.append(counts[0])
            s.us += 40

    s.us += 200000
    service(400)                                   # the second buffer catches up
    assert all(s.pixel(x, y, 0) == s.pixel(x, y, 1) for x in range(0, W, 7) for y in range(0, H, 5))
    s.touch(42, 2 * 40 + 20, 3)                    # Triggers tab
    service(20)
    s.touch(42, 2 * 40 + 20, 5)
    s.us += 50000                                  # the lift counts after 40 ms
    service(600)
    assert s.pixel(2, 100) == C_ACCENT             # the tab marker moved
    s.touch(84 + 10 + 84 + 30, 14 + 20, 3)         # preset "Feedback"
    service(20)
    s.touch(84 + 10 + 84 + 30, 14 + 20, 5)
    s.us += 50000                                  # the lift counts after 40 ms
    service(100)
    assert unpack("<I", c.mem_read(sym["panel_preset"], 4))[0] == 1
    s.touch(W - 12 - 20, 128 + 26, 3)              # reduction +
    service(20)
    s.touch(W - 12 - 20, 128 + 26, 5)
    s.us += 50000                                  # the lift counts after 40 ms
    service(100)
    assert c.mem_read(b.run("ds5_link_config"), 31)[18] == 8
    s.us += 1200000                                # the save delay
    service(600)
    c.hook_del(hook)
    for slot in SLOTS:
        raw = bytes(c.mem_read(slot, 152))
        magic, size, version, serial = unpack_from("<IHHI", raw)
        assert (magic, size, version) == (0x31475344, 152, 2) and crc32(raw[:148]) == unpack_from("<I", raw, 148)[0]
        assert serial == 42 and raw[12 + 18] == 8 and raw[12 + 31 + 11] == 10 and raw[134:138] == bytes((0x20, 0x60, 0xff, 1))
        assert raw[138:144] == PAD and raw[144:147] == bytes((1, 2, 1))
    assert b.run("ui_screen_on") == 1
    b.run("ui_toggle_screen")
    assert b.run("ui_screen_on") == 0
    b.run("ui_service", 1, 0, budget=5000000)
    b.run("ui_wake")
    assert b.run("ui_screen_on") == 1
    import os
    if os.environ.get("GUI_PROFILE"):
        print(sorted(((n, i) for i, n in enumerate(calls)), reverse=True)[:12])
    if png:
        from PIL import Image
        image = Image.new("RGB", (W, H))
        image.putdata([(p >> 16 & 255, p >> 8 & 255, p & 255) for p in
                       (s.pixel(x, y) for y in range(H) for x in range(W))])
        image.save(png)
    print(f"ARM: ds5-gui.bin applied (500 Hz, reduction 7, Triangle->Circle, colour, preset), first frame "
          f"in both buffers, Triggers page taps reached the bridge, copy sealed in {len(SLOTS)} windows, "
          f"a newly paired pad remembered; "
          f"{len(calls)} ui_service calls, at most {max(calls)} instructions")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--png")
    args = parser.parse_args()
    run(args.elf, args.png)
    adopt(args.elf)
    upgrade(args.elf)
    host_writes(args.elf)
