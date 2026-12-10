"""Check the linked NanoOS copy routine's data, access widths and exact bounds."""
import argparse

from test_arm_transport import Board, SCRATCH


def check(elf):
    board = Board(elf)
    cpu = board.cpu
    end = 0x08200000  # MM_LCD, immediately after the CPU kernel region
    # Model the two tested ranges with accessors. In Unicorn 2.1.4 ordinary
    # RAM tracing hooks can change the result of a Thumb conditional load/store
    # sequence depending on the linked address. Here the callbacks provide the
    # storage and observe each bus transaction at its actual width.
    checking = False
    widths = set()
    byte_only = False
    src = dst = size = 0

    def access(start, address, width):
        if not checking:
            return
        assert start <= address and address + width <= start + size
        assert address % width == 0
        assert not byte_only or width == 1
        widths.add(width)

    def read(cpu, offset, width, region):
        base, data = region
        access(src, base + offset, width)
        return int.from_bytes(data[offset:offset+width], "little")

    def write(cpu, offset, width, value, region):
        base, data = region
        access(dst, base + offset, width)
        data[offset:offset+width] = value.to_bytes(width, "little")

    cpu.mem_unmap(SCRATCH, 8192)
    cpu.mem_unmap(end-4096, 4096)
    for base in (SCRATCH, end-4096):
        region = base, bytearray(8192)
        cpu.mmio_map(base, 8192, read, region, write, region)
    cases = 0

    def copy(source, dest, length, external=False):
        nonlocal src, dst, size, byte_only, cases, checking
        src, dst, size, byte_only = source, dest, length, external
        payload = bytes((i*31+7)&255 for i in range(size))
        cpu.mem_write(src-1, b"\x73"+payload+b"\x74")
        cpu.mem_write(dst-1, b"\x89"*(size+2))
        checking = True
        assert board.run("memcpy", dst, src, size) == dst
        checking = False
        assert cpu.mem_read(dst-1,size+2) == b"\x89"+payload+b"\x89"
        assert cpu.mem_read(src-1,size+2) == b"\x73"+payload+b"\x74"
        cases += 1

    for i in range(4):
        for j in range(4):
            for length in [*range(81),128,255,256,257,399,675,1024]:
                copy(SCRATCH+8+i, SCRATCH+4104+j, length)
    for start in (end-64, end-63, end-1, end, end+1):
        external = start+64 > end
        copy(start,SCRATCH+8,64,external)
        copy(SCRATCH+8,start,64,external)
    assert {1,2,4} <= widths
    print(f"{cases} ARM copies passed, observed bus accesses aligned and within bounds; external copies used bytes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    check(parser.parse_args().elf)
