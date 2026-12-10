"""Run the packaged launcher's takeover path under Unicorn.

Loads app.hbapp at a non-zero base, applies its HRL1 relocations, stages the
kernel in a high buffer, runs nl_takeover from SVC mode until it branches to
0x08000000, and checks the copied kernel, quiesce writes and boot registers.
MMIO is plain RAM with a ticking 1 MHz counter; cache/MMU ops are not modeled.
"""
import struct
import sys
import zipfile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_MEM_READ, UC_HOOK_CODE
from unicorn.arm_const import *

pkg, kernel_path, lst = sys.argv[1], sys.argv[2], sys.argv[3]
app = zipfile.ZipFile(pkg).read("NanoDS5.nanoapp/app.hbapp")
magic, entry, img, span, n, align = struct.unpack_from("<6I", app)
assert magic == 0x314C5248
relocs = struct.unpack_from(f"<{n}I", app, 24 + img)
syms = {}
for line in open(lst):
    parts = line.split()
    if len(parts) == 2 and parts[1].startswith("<") and parts[1].endswith(">:"):
        syms[parts[1][1:-2]] = int(parts[0], 16)

BASE = 0x09a00000
image = bytearray(app[24:24 + img]) + bytearray(span - img)
for off in relocs:
    v = struct.unpack_from("<I", image, off)[0]
    struct.pack_into("<I", image, off, v + BASE)

kernel = open(kernel_path, "rb").read()
STAGE = 0x09400000
uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
uc.mem_map(0x08000000, 0x04000000)                 # DRAM
for base in (0x38200000, 0x38300000, 0x38400000, 0x38700000, 0x38a00000,
             0x38e00000, 0x39000000, 0x39700000, 0x3c700000):
    uc.mem_map(base, 0x10000)
uc.mem_write(0x08000000, b"\xee" * 0x100000)      # RetailOS text to be overwritten
uc.mem_write(BASE, bytes(image))
uc.mem_write(STAGE, kernel)

nl_args = None
# nl_args/nl_stack are bss symbols; find them from the literal pool targets.
lit = struct.unpack_from("<2I", image, syms["nl_takeover"] + 0xa0)
stack, nl_args = lit[0] - BASE, lit[1] - BASE
uc.mem_write(BASE + nl_args, struct.pack("<3I", STAGE, len(kernel), 0))

# OS display object with the quiesce byte; DMA channel 3 of engine 1 "running".
uc.mem_write(0x08ae642c, struct.pack("<I", 0x09000000))
uc.mem_write(0x38200110 + 0x20 * 3, struct.pack("<I", 1))
tick = [0]
def counter(u, access, addr, size, value, data):
    tick[0] += 7
    u.mem_write(0x3c700084, struct.pack("<I", tick[0]))
uc.hook_add(UC_HOOK_MEM_READ, counter, begin=0x3c700084, end=0x3c700087)
seen = set()
def code(u, addr, size, data):
    seen.add(addr)
uc.hook_add(UC_HOOK_CODE, code, begin=BASE, end=BASE + span)

uc.reg_write(UC_ARM_REG_CPSR, 0x13)                # SVC, as from the hooked dispatcher
uc.reg_write(UC_ARM_REG_SP, 0x0be00000)
uc.emu_start(BASE + syms["nl_takeover"], 0x08000000, count=20_000_000)

assert uc.reg_read(UC_ARM_REG_PC) == 0x08000000
copied = bytes(uc.mem_read(0x08000000, len(kernel)))
assert copied == kernel, "kernel copy differs"
assert uc.reg_read(UC_ARM_REG_R1) == 0x1097
assert uc.reg_read(UC_ARM_REG_LR) == BASE + syms["nl_reset"]
flags = struct.unpack("<3I", uc.mem_read(BASE + nl_args, 12))[2]
assert flags & 0x80000000, hex(flags)
assert flags & (1 << 4), "running DMA channel was not aborted"
assert uc.mem_read(0x09000000 + 0x772, 1)[0] == 1, "display quiesce flag"
assert struct.unpack("<I", uc.mem_read(0x38400804, 4))[0] & 2, "USB soft disconnect"
assert struct.unpack("<I", uc.mem_read(0x38e00014, 4))[0] == 0xffffffff
assert struct.unpack("<I", uc.mem_read(0x38e01014, 4))[0] == 0xffffffff
assert uc.reg_read(UC_ARM_REG_CPSR) & 0x1c0 == 0x1c0, "A/I/F not masked"
print(f"kernel {len(kernel)} B copied to 0x08000000 and entered; quiesce flags {flags:#x}")
