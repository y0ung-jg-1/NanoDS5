"""Replay foreground packet submission and TXFE in the ARM DWC2 driver."""
import argparse
from struct import pack, unpack

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from test_arm_transport import Board, SCRATCH

BASE = 0x38400000
GRSTCTL, GINTSTS, GINTMSK, GHWCFG2 = 0x10, 0x14, 0x18, 0x48
DAINT, DIEPEMPMSK = 0x818, 0x834


class Controller:
    def __init__(self, elf):
        self.board = Board(elf)
        cpu = self.board.cpu
        cpu.mem_map(BASE, 0x10000)
        cpu.mem_write(self.board.symbols["_dwc2_controller"], pack("<IIBBxxI", BASE, 0, 8, 6, 4096))
        self.staged = bytearray()
        cpu.hook_add(UC_HOOK_MEM_READ, self.flush_done, begin=BASE+GRSTCTL, end=BASE+GRSTCTL+3)
        cpu.hook_add(UC_HOOK_MEM_WRITE, self.write_fifo, begin=BASE+0x1000, end=BASE+0xffff)
        self.set(GHWCFG2, 7 << 10)
        self.set(GINTMSK, 1 << 12)
        self.set(GINTSTS, 1 << 12)
        self.board.run("dcd_int_handler", 0)

    def set(self, reg, value):
        self.board.cpu.mem_write(BASE + reg, pack("<I", value))

    def get(self, reg):
        return unpack("<I", self.board.cpu.mem_read(BASE + reg, 4))[0]

    def flush_done(self, cpu, access, addr, size, value, user):
        self.set(GRSTCTL, 0)

    def write_fifo(self, cpu, access, addr, size, value, user):
        assert size == 4 and addr == BASE + (self.ep + 1) * 0x1000
        tsiz = self.get(self.reg + 0x10)
        remaining = tsiz & 0x7ffff
        count = min(4, remaining)
        assert count
        self.staged.extend(pack("<I", value)[:count])
        self.set(self.reg + 0x10, tsiz - count)
        self.set(self.reg + 0x18, self.get(self.reg + 0x18) - 1)

    def open(self, ep, kind, mps, interval):
        self.ep = ep
        self.reg = 0x900 + ep * 0x20
        self.board.cpu.mem_write(SCRATCH, pack("<BBBBHB", 7, 5, 0x80 | ep, kind, mps, interval))
        assert self.board.run("dcd_edpt_open", 0, SCRATCH)

    def poll_tx(self):
        self.set(GINTSTS, 1 << 18)
        self.set(DAINT, 1 << self.ep)
        self.set(self.reg + 8, 1 << 7)
        self.board.run("dcd_int_handler", 0)

    def check(self, data, words, immediate):
        self.staged.clear()
        self.board.cpu.mem_write(SCRATCH+32, data)
        self.set(self.reg + 0x18, words)
        assert self.board.run("dcd_edpt_xfer", 0, 0x80 | self.ep, SCRATCH+32, len(data))
        assert bool(self.staged) == immediate, (self.ep, len(data), words, self.staged)
        assert bool(self.get(DIEPEMPMSK) & (1 << self.ep)) == (not immediate)
        if words < (len(data)+3)//4:
            self.poll_tx()
            assert not self.staged
            self.set(self.reg + 0x18, (len(data)+3)//4)
        self.poll_tx()
        assert self.staged == data
        assert not (self.get(DIEPEMPMSK) & (1 << self.ep))
        self.poll_tx()
        assert self.staged == data

    def check_independent_endpoints(self, deferred):
        # An unfilled mic FIFO keeps its TXFE mask while a game report is staged.
        self.open(1, 1, 196, 4)
        self.set(self.reg + 0x18, 0)
        mic = bytes(range(192))
        self.board.cpu.mem_write(SCRATCH+128, mic)
        assert self.board.run("dcd_edpt_xfer", 0, 0x81, SCRATCH+128, len(mic))
        self.open(3, 3, 64, 4)
        pad = bytes(reversed(range(64)))
        self.board.cpu.mem_write(SCRATCH+32, pad)
        self.set(self.reg + 0x18, 16)
        self.staged.clear()
        assert self.board.run("dcd_edpt_xfer", 0, 0x83, SCRATCH+32, len(pad))
        if deferred:
            assert not self.staged
            self.poll_tx()
        assert self.staged == pad and self.get(DIEPEMPMSK) == 2
        self.staged.clear()
        self.ep, self.reg = 1, 0x920
        self.set(self.reg + 0x18, 48)
        self.poll_tx()
        assert self.staged == mic and not self.get(DIEPEMPMSK)


def run(elf, deferred):
    c = Controller(elf)
    cases = 0
    for ep, kind, mps, sizes in [(3, 3, 64, [64]), (1, 1, 196, [188, 192, 196]), (5, 3, 8, [6])]:
        c.open(ep, kind, mps, 4)
        for size in sizes:
            data = bytes((i*13+ep) & 255 for i in range(size))
            words = (size+3)//4
            for free in [0, words-1, words, words+1]:
                c.check(data, free, not deferred and free >= words)
                cases += 1
    Controller(elf).check_independent_endpoints(deferred)
    print(f"ARM DWC2: {cases} FIFO capacity and packet-size cases passed ({'deferred' if deferred else 'eager'}).")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--deferred", action="store_true", help="expect the unmodified 0.19.0 transmit path")
    args = parser.parse_args()
    run(args.elf, args.deferred)
