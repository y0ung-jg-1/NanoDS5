"""Replay RX FIFO ordering while retiring an active isochronous OUT endpoint."""
import argparse
from collections import deque
from struct import pack

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from test_arm_dwc2_fifo import BASE, GINTSTS, Controller
from test_arm_transport import SCRATCH


def verify(elf, interval, completes_during_stop):
    c = Controller(elf)
    b = c.board
    c.set(0x808, 2 if interval == 1 else 0)  # DSTS enumerated speed
    dctl, rx_status, epctl, epint = 0x804, 0x020, 0xb40, 0xb48
    marker, rx_data = 1 << 17, 2 << 17
    rx_level, nak_effective = 1 << 4, 1 << 7
    enable, disable = 1 << 31, 1 << 30
    game = b"game-output!"
    audio = bytes(range(32))
    statuses = deque([rx_data | (len(game)<<4) | 4, rx_data | (len(audio)<<4) | 2, marker])
    payload = deque(game + audio)
    ep_requests = []
    nak_requests = []
    pending = 0

    def read(cpu, access, addr, size, value, user):
        nonlocal pending
        if addr == BASE+dctl:
            c.set(dctl, 0)  # global NAK set/clear are write-only commands
        elif addr == BASE+epint:
            c.set(epint, pending)
        elif addr == BASE+rx_status:
            status = statuses.popleft()
            c.set(rx_status, status)
            if status == marker:
                assert not payload
                c.set(GINTSTS, nak_effective)
                if completes_during_stop:
                    c.set(epctl, c.get(epctl) & ~enable)
                    pending |= 1
        elif addr == BASE+0x1000:
            cpu.mem_write(addr, bytes(payload.popleft() for _ in range(4)))

    def write(cpu, access, addr, size, value, user):
        nonlocal pending
        if addr == BASE+dctl:
            nak_requests.append(value)
            c.set(GINTSTS, rx_level if value & (1 << 9) else 0)
        elif addr == BASE+epctl and value & disable:
            ep_requests.append(value)
            pending |= 2
        elif addr == BASE+epint:
            pending &= ~value  # write-one-to-clear

    for reg in (dctl, rx_status, epint, 0x1000):
        b.cpu.hook_add(UC_HOOK_MEM_READ, read, begin=BASE+reg, end=BASE+reg+3)
    for reg in (dctl, epctl, epint):
        b.cpu.hook_add(UC_HOOK_MEM_WRITE, write, begin=BASE+reg, end=BASE+reg+3)

    playback_desc = pack("<BBBBHB", 7, 5, 2, 9, 392, interval)
    b.cpu.mem_write(SCRATCH, playback_desc)
    assert b.run("dcd_edpt_iso_alloc", 0, 2, 392)
    assert b.run("dcd_edpt_iso_activate", 0, SCRATCH)
    b.cpu.mem_write(SCRATCH+16, pack("<BBBBHB", 7, 5, 4, 3, 64, interval))
    assert b.run("dcd_edpt_open", 0, SCRATCH+16)
    assert b.run("dcd_edpt_xfer", 0, 4, SCRATCH+64, 64)
    assert b.run("dcd_edpt_xfer", 0, 2, SCRATCH+256, 392)
    assert c.get(epctl) & enable
    # A pending RX data status can precede the NAK marker on the shared FIFO.
    assert b.run("dcd_edpt_iso_activate", 0, SCRATCH, budget=12000)
    assert not statuses and not payload
    assert bytes(b.cpu.mem_read(SCRATCH+64, len(game))) == game
    assert bytes(b.cpu.mem_read(SCRATCH+256, len(audio))) == audio
    assert len(ep_requests) == int(not completes_during_stop)
    assert nak_requests == [1 << 9, 1 << 10]
    assert not pending and not (c.get(epctl) & enable)
    assert b.run("dcd_edpt_xfer", 0, 2, SCRATCH+1024, 392)
    assert c.get(epctl) & enable


def verify_hs_parity(elf, arrives_during_flip):
    c = Controller(elf)
    b = c.board
    dsts, dctl, rx_status, epctl, epint = 0x808, 0x804, 0x020, 0xb40, 0xb48
    marker, rx_data = 1 << 17, 2 << 17
    rx_level, nak_effective, incomp_out = 1 << 4, 1 << 7, 1 << 21
    enable, disable, even, odd = 1 << 31, 1 << 30, 1 << 28, 1 << 29
    game = b"hid-out!"
    audio = bytes(range(32))
    statuses = deque()
    payload = deque()
    pending = 0
    disables = 0
    last_parity = []
    epctl_val = 0

    def clock(frame):
        c.set(dsts, (frame & 0x3fff) << 8)  # DCFG_SPEED_HIGH = 0

    def read(cpu, access, addr, size, value, user):
        nonlocal pending, epctl_val
        if addr == BASE + dctl:
            c.set(dctl, 0)
        elif addr == BASE + epctl:
            c.set(epctl, epctl_val)
        elif addr == BASE + epint:
            c.set(epint, pending)
        elif addr == BASE + rx_status:
            status = statuses.popleft()
            c.set(rx_status, status)
            if status == marker:
                assert not payload
                c.set(GINTSTS, nak_effective)
                if arrives_during_flip:
                    epctl_val &= ~enable
                    pending |= 1  # DOEPINT_XFRC
        elif addr == BASE + 0x1000:
            cpu.mem_write(addr, bytes(payload.popleft() for _ in range(4)))

    def write(cpu, access, addr, size, value, user):
        nonlocal pending, disables, epctl_val
        if addr == BASE + dctl:
            c.set(GINTSTS, rx_level if value & (1 << 9) else 0)
        elif addr == BASE + epctl:
            if value & disable:
                disables += 1
                pending |= 2  # DOEPINT_EPDISD
                epctl_val = value & ~(enable | disable | even | odd)
            elif value & enable:
                assert bool(value & even) ^ bool(value & odd)
                last_parity.append(1 if (value & odd) else 0)
                epctl_val = value & ~(even | odd)
            else:
                epctl_val = value & ~(even | odd)
        elif addr == BASE + epint:
            pending &= ~value

    for reg in (dctl, epctl, rx_status, epint, 0x1000):
        b.cpu.hook_add(UC_HOOK_MEM_READ, read, begin=BASE + reg, end=BASE + reg + 3)
    for reg in (dctl, epctl, epint):
        b.cpu.hook_add(UC_HOOK_MEM_WRITE, write, begin=BASE + reg, end=BASE + reg + 3)

    # Start near 14-bit microframe wraparound so age calculation crosses 0x3fff -> 0.
    start = 0x3ff8
    clock(start)
    playback_desc = pack("<BBBBHB", 7, 5, 2, 9, 392, 4)
    b.cpu.mem_write(SCRATCH, playback_desc)
    assert b.run("dcd_edpt_iso_alloc", 0, 2, 392)
    assert b.run("dcd_edpt_iso_activate", 0, SCRATCH)
    b.cpu.mem_write(SCRATCH + 16, pack("<BBBBHB", 7, 5, 4, 3, 64, 4))
    assert b.run("dcd_edpt_open", 0, SCRATCH + 16)
    assert b.run("dcd_edpt_xfer", 0, 4, SCRATCH + 64, 64)
    assert b.run("dcd_edpt_xfer", 0, 2, SCRATCH + 256, 392)
    assert last_parity == [0]

    # Missed even microframes within two 1 ms periods must not trigger a flip.
    for delta in (2, 8, 15):
        clock(start + delta)
        c.set(GINTSTS, incomp_out)
        b.run("dcd_int_handler", 0)
        assert disables == 0 and last_parity == [0]

    # After 16 microframes (2 ms) without packets, flip parity while draining HID OUT.
    clock(start + 16)
    statuses.append(rx_data | (len(game) << 4) | 4)
    payload.extend(game)
    if arrives_during_flip:
        statuses.append(rx_data | (len(audio) << 4) | 2)
        payload.extend(audio)
    statuses.append(marker)
    c.set(GINTSTS, incomp_out)
    b.run("dcd_int_handler", 0, budget=20000)
    assert not statuses and not payload
    assert bytes(b.cpu.mem_read(SCRATCH + 64, len(game))) == game

    if arrives_during_flip:
        # Packet completed during SGONAK drain: keep parity and leave XFRC pending.
        assert disables == 0 and last_parity == [0] and (pending & 1)
        assert bytes(b.cpu.mem_read(SCRATCH + 256, len(audio))) == audio
    else:
        assert disables == 1 and last_parity == [0, 1] and (epctl_val & enable)
        # Re-arming after a received odd packet stays locked on odd parity.
        epctl_val &= ~enable
        clock(start + 17)
        assert b.run("dcd_edpt_xfer", 0, 2, SCRATCH + 512, 392)
        assert last_parity == [0, 1, 1]
        # Another 2 ms stall flips back to even.
        clock(start + 33)
        statuses.append(marker)
        c.set(GINTSTS, incomp_out)
        b.run("dcd_int_handler", 0, budget=20000)
        assert disables == 2 and last_parity == [0, 1, 1, 0]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for interval in (1, 4):
        for completed in (False, True):
            verify(args.elf, interval, completed)
    for arrives_during_flip in (False, True):
        verify_hs_parity(args.elf, arrives_during_flip)
    print("ARM DWC2: OUT stop/reopen and HS odd/even microframe parity alignment passed")
