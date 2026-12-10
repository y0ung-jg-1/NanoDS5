"""Replay H4 at the NanoOS UART registers in the linked fast-UART ARM image.

Starts the version query and the paired-link phase with synthetic board state.
Uses pyelftools and Unicorn. No Bluetooth addresses or keys leave the ELF.
"""
import argparse
from collections import deque
from struct import pack, unpack_from
from zlib import crc32

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (
    UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1,
    UC_ARM_REG_R2, UC_ARM_REG_R3,
)

UART = 0x3DB00000
CLOCK = 0x3C500000
TIMER = 0x3C700000
STOP = 0x081FF000
SCRATCH = 0x081F0000


class Board:
    def __init__(self, filename):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM)
        self.cpu.mem_map(0x08000000, 0x200000)
        self.cpu.mem_map(0x08500000, 0x10000)
        for page in (UART, CLOCK, TIMER):
            self.cpu.mem_map(page, 4096)
        with open(filename, "rb") as f:
            elf = ELFFile(f)
            self.symbols = {s.name: s.entry.st_value for s in elf.get_section_by_name(".symtab").iter_symbols()}
            for seg in elf.iter_segments(type="PT_LOAD"):
                if seg.data():
                    self.cpu.mem_write(seg.header.p_vaddr, seg.data())
        self.rx = deque()
        self.tx = bytearray()
        self.fifo_space = 1024
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.read_uart, begin=UART, end=UART+0xff)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.write_uart, begin=UART, end=UART+0xff)

    def read_uart(self, cpu, access, address, size, value, user):
        if address == UART+0x10:
            value = bool(self.rx)
        elif address == UART+0x24:
            value = self.rx.popleft()
        elif address == UART+0x18:
            value = 0 if self.fifo_space else 0x200
        else:
            return
        cpu.mem_write(address, int(value).to_bytes(size, "little"))

    def write_uart(self, cpu, access, address, size, value, user):
        if address == UART+0x20:
            assert self.fifo_space, "wrote to a full UART FIFO"
            self.tx.append(value & 255)
            self.fifo_space -= 1

    def run(self, function, *args, budget=200000):
        cpu = self.cpu
        cpu.reg_write(UC_ARM_REG_SP, STOP-0x100)
        cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        for reg, arg in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            cpu.reg_write(reg, arg)
        cpu.emu_start(self.symbols[function] | 1, STOP, count=budget)
        assert cpu.reg_read(UC_ARM_REG_PC) == STOP, (function, hex(cpu.reg_read(UC_ARM_REG_PC)))
        return cpu.reg_read(UC_ARM_REG_R0)

    def receive(self, h4):
        self.rx.extend(h4)
        self.run("bt_service")
        assert not self.rx

    def take(self):
        result = bytes(self.tx)
        self.tx.clear()
        return result

    def complete(self, opcode, status, data=b""):
        self.receive(bytes([4, 0x0e, 4+len(data), 1])+pack("<HB", opcode, status)+data)

    def service(self, now_ms=100):
        self.run("ds5_nano_service", now_ms)
        return self.take()

    def l2cap(self, cid, payload, handle=17):
        first = pack("<HH", len(payload), cid)+payload[:5]
        more = payload[5:]
        self.receive(b"\x02"+pack("<HH", 0x2000 | handle, len(first))+first)
        if more:
            self.receive(b"\x02"+pack("<HH", 0x1000 | handle, len(more))+more)

    def give_credit(self, n, handle=17):
        self.receive(b"\x04\x13\x05\x01"+pack("<HH", handle, n))


def sealed(p):
    return p+pack("<I", crc32(p))


def negotiate(b, manufacturer, clock, status, *, acl_mtu=27):
    b.cpu.mem_write(b.symbols["bt"], pack("<I", 3))  # BT_VER
    b.cpu.mem_write(CLOCK+0x10, pack("<I", clock))
    b.cpu.mem_write(UART+0x28, pack("<I", 12))
    b.complete(0x1001, 0, pack("<BHBHH", 6, 0, 6, manufacturer, 0x4204))
    if manufacturer == 15 and clock == 0:
        assert b.take() == bytes.fromhex("01 18 fc 06 00 00 60 e3 16 00")
        assert b.cpu.mem_read(UART+0x28, 4) == pack("<I", 12)
        b.complete(0xfc18, status)
    assert b.take() == bytes.fromhex("01 05 10 00")
    expected = 0 if manufacturer == 15 and not clock and not status else 12
    assert b.cpu.mem_read(UART+0x28, 4) == pack("<I", expected)
    b.complete(0x1005, 0, pack("<HBHH", acl_mtu, 0, 2, 0))
    assert b.take() == bytes.fromhex("01 01 0c 08 ff ff ff ff ff ff ff 1f")


def connect_peer(b, edge=False):
    b.run("link_clear")
    b.cpu.mem_write(b.symbols["bt"], pack("<I", 10))  # BT_HID
    b.cpu.mem_write(b.symbols["bt"]+18, pack("<H", 17))
    b.cpu.mem_write(b.symbols["remote"], pack("<HH", 0x60, 0x61))
    for rid, size in ((5, 41), (9, 20), (0x20, 64)):
        assert b.service() == bytes.fromhex("02 11 20 06 00 02 00 60 00 43")+bytes([rid])
        b.give_credit(1)
        body = bytearray([0xa3, rid])+bytes(size-5)
        if rid == 0x20 and edge:
            body[23] = 0x44
        b.l2cap(0x41, sealed(body))
    assert b.run("ds5_link_product") == (0x0df2 if edge else 0x0ce6)


def exercise(b):
    connect_peer(b)
    body = bytearray([0xa1, 0x31, 0]) + bytes(range(72))
    body[56] &= ~4  # Keep the mic unmuted during the game-output and haptics test.
    sensor = sealed(body)
    b.l2cap(0x42, sensor)
    b.run("ds5_link_input", SCRATCH)
    assert bytes(b.cpu.mem_read(SCRATCH, 64)) == b"\x01"+sensor[3:66]
    state = bytes(range(47))
    b.cpu.mem_write(SCRATCH, state)
    assert b.run("ds5_link_queue", b.run("ds5_link_epoch"), SCRATCH, len(state)) == 1
    b.fifo_space = 3
    data = b.service()
    assert len(data) == 3 and not b.service()  # return to USB while UART cannot accept bytes
    b.fifo_space = 1024
    data += b.service()
    data += b.service()
    assert not b.service()  # the two negotiated packet credits are in use
    b.give_credit(2)
    data += b.service()
    data += b.service()
    message = reassemble(data, 79)
    assert message[:4] == bytes.fromhex("a2 31 00 10")
    expected_state = bytearray(state)
    if "ds5_codec_step" in b.symbols:
        expected_state[1] |= 0x80
        expected_state[37] = (state[37] & 0xf8) | 2
    assert message[4:51] == expected_state and message == sealed(message[:-4])

    b.give_credit(2)
    b.run("ds5_link_playback", 1)
    expected = bytearray()
    offset = 0
    for batch in range(24):
        count = min((47, 48, 49)[batch % 3], 1024 - offset)
        if not count:
            break
        pcm = bytearray()
        for i in range(offset, offset + count):
            left, right = ((i * 97) % 65536 - 32768, 32767 - (i * 53) % 65536)
            pcm.extend(pack("<hhhh", 16384, -16384, left, right))
            if i % 16 == 0:
                expected.extend(pack("bb", int(left * 127 / 32768), int(right * 127 / 32768)))
        b.cpu.mem_write(SCRATCH, bytes(pcm))
        b.run("ds5_link_pcm", SCRATCH, len(pcm))
        offset += count
    assert offset == 1024 and len(expected) == 128
    for mtu in (142, 143):
        request = pack("<BBHHHBBH", 4, 7, 8, 0x42, 0, 1, 2, mtu)
        b.l2cap(1, request)
        assert reassemble(b.service(), 10, cid=1) == bytes.fromhex("05 07 06 00 61 00 00 00 00 00")
        b.give_credit(1)
        if mtu == 142:
            assert not b.service()  # leave both haptics frames queued
    data = bytearray()
    for _ in range(3):
        data += b.service() + b.service()
        assert not b.service()
        b.give_credit(2)
    audio = reassemble(data, 143)
    assert audio[:11] == bytes.fromhex("a2 32 10 91 04 66 30 30 00 d2 40")
    assert audio[11:-4] == expected and audio == sealed(audio[:-4])


def reassemble(data, size, cid=0x61, link=17, *, mtu=27):
    message = bytearray()
    while data:
        assert data[0] == 2
        handle, length = unpack_from("<HH", data, 1)
        assert length <= mtu and len(data) >= 5+length
        if not message:
            assert handle == (0x2000 | link) and data[5:9] == pack("<HH", size, cid)
            message.extend(data[9:5+length])
        else:
            assert handle == (0x1000 | link)
            message.extend(data[5:5+length])
        data = data[5+length:]
    assert len(message) == size
    return message


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    elf = parser.parse_args().elf
    for manufacturer, clock, status in ((15, 0, 1), (15, 1 << 16, 0), (1, 0, 0), (15, 0, 0)):
        board = Board(elf)
        negotiate(board, manufacturer, clock, status)
    exercise(board)
    print("ARM UART replay passed: rate ACK/rejection/clock/model, ACL credits, FIFO stalls, feature reads, bidirectional HID and fragmented haptics")
