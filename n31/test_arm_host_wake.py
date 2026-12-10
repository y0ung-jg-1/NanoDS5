"""Exercise NanoOS USB suspend, controller button wake and Windows enumeration."""

import argparse
from struct import pack

from test_arm_mouse import USBHost, connect_mouse, failed_transfer
from test_arm_rx import frame
from test_arm_transport import TIMER, Board, connect_peer, negotiate, sealed
from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE


def observe_wake_pulse(board):
    """Record DCTL.RWUSIG register edges and advance the timer during the PHY delay."""
    base = 0x38400000
    cpu = board.cpu
    cpu.mem_map(base, 4096)
    clock = TIMER + 0x84
    edges = []

    def dctl(cpu, access, addr, size, val, _):
        edges.append((val & 1, int.from_bytes(cpu.mem_read(clock, 4), "little")))

    def timer(cpu, access, addr, size, val, _):
        if edges and edges[-1][0]:
            us = int.from_bytes(cpu.mem_read(clock, 4), "little")
            cpu.mem_write(clock, pack("<I", (us + 25) & 0xFFFFFFFF))

    cpu.hook_add(UC_HOOK_MEM_WRITE, dctl, begin=base + 0x804, end=base + 0x804)
    cpu.hook_add(UC_HOOK_MEM_READ, timer, begin=clock, end=clock)
    return edges


def set_wake(usb, value):
    body = bytearray(usb.control(0xC1, 1, 0xF7, 4, 18))
    body[17] = value
    usb.control(0x41, 2, 0xF6, 4, 19, b"\x01" + body)
    assert usb.control(0xA1, 1, 0x3F7, 0, 19)[18] == int(value == 1)


def reenumerate(usb, now):
    usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
    usb.tick(now)
    assert not usb.attached
    usb.tick(now + 250)
    usb.enumerate()


def peer_change_during_suspend(elf, speed, wake, allowed, next_model):
    b = Board(elf)
    usb = USBHost(b, speed)
    edges = observe_wake_pulse(b)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    if wake:
        set_wake(usb, 1)
        reenumerate(usb, 252)
        if allowed:
            usb.control(0, 3, 1, 0, 0)
    usb.tick(600)
    usb.complete(0x83)
    b.receive(frame(11))
    assert usb.complete(0x83)[8] == 0x88  # host last saw triangle held
    in_flight = next_model == "standard"
    if in_flight:
        b.receive(frame(13))
        assert 0x83 in usb.armed
    usb.event(4, b"")
    b.receive(bytes.fromhex("04 05 04 00 11 00 08"))  # HCI Disconnection Complete: link timeout
    usb.tick(601)
    assert usb.attached and b.run("tud_suspended"), "USB disconnected while the host was suspended"
    if next_model:
        # Let the unbonded test peer's automatic page/inquiry leave the UART
        # before the fixture supplies a newly connected HID peer.
        b.receive(bytes.fromhex("04 0e 03 01 00 00"))
        b.fifo_space = 1024
        search = b.service(601)
        assert search[:3] in (bytes.fromhex("01 05 04"), bytes.fromhex("01 01 04"))
        b.receive(bytes.fromhex("04 0f 04 00 01") + search[1:3])
        connect_peer(b, edge=next_model == "edge")
        b.receive(frame(29))
    signalled = bool(allowed and next_model)
    usb.tick(900 if signalled else 5900)
    assert usb.attached and len(edges) == (2 if signalled else 0)
    usb.event(5, b"")
    resume = b.run("tusb_time_millis_api")
    neutral = bytearray(64)
    neutral[0:5] = bytes([1, 128, 128, 128, 128])
    neutral[8], neutral[33], neutral[37] = 8, 128, 128
    assert usb.control(0xa1, 1, 0x0101, 0, 64) == neutral, "old USB identity reported the replacement peer"
    if signalled:
        usb.tick(resume)
        if in_flight:
            old = usb.complete(0x83)
            assert (old[1], old[8]) == (14, 0x88)
        usb.tick(resume + 1)
        assert usb.attached and 0x83 in usb.armed, "host did not receive the release during wake settling"
        usb.armed.pop(0x83)
        usb.event(7, pack("<BBxxI", 0x83, 1, 0))  # failed release must retry
        usb.tick(resume + 2)
        assert usb.complete(0x83) == neutral
        usb.tick(resume + 3)
        assert 0x83 not in usb.armed
        usb.tick(resume + 1999)
        assert usb.attached
        resume += 2000
    usb.tick(resume)
    assert not usb.attached
    usb.tick(resume + 250)
    product, _ = usb.enumerate()
    expected_product = {"standard": 0x0ce6054c, "edge": 0x0df2054c, None: 0x4003cafe if wake else 0x4002cafe}
    assert product == expected_product[next_model]
    if next_model:
        usb.tick(resume + 251)
        first = usb.complete(0x83)
        assert (first[1], first[8]) == (30, 0x88)
        b.receive(frame(30))
        assert usb.complete(0x83)[8] == 8


def held_accessories(elf, speed, late):
    b, usb = connect_mouse(elf, speed, wake_keyboard=True)
    edges = observe_wake_pulse(b)
    cfg = bytearray(usb.control(0xc1, 1, 0xf7, 4, 31))
    cfg[14] = 1  # expose media and keyboard shortcuts alongside the mouse
    usb.control(0x41, 2, 0xf6, 4, 32, b"\x01" + cfg)
    reenumerate(usb, 510)
    usb.control(0, 3, 1, 0, 0)
    # L1+R1 holds Ctrl+C. Triangle+touchpad emits Volume Up.
    slots = bytes([12, 13, 0, 1, 6, 0, 2, 11, 21, 2, 0xe9, 0, 0, 0])
    usb.control(0x41, 2, 0xfb, 4, len(slots), slots)
    usb.tick(800)
    state = bytearray(75)
    state[:7] = bytes([0xa1, 0x31, 1, 128, 128, 128, 128])
    state[10], state[35], state[39] = 8, 128, 128
    b.l2cap(0x42, sealed(state))
    state[10:13] = bytes([0x88, 3, 2])
    b.l2cap(0x42, sealed(state))
    assert usb.complete(0x85) == bytes([3, 1, 0, 0, 0, 0])
    usb.tick(801)
    keys = bytes([1, 0, 6, 0, 0, 0, 0, 0])
    media = bytes([1, 0xe9, 0])
    if not late:
        assert usb.complete(0x85) == media and usb.complete(0x86) == keys
    usb.event(4, b"")
    connect_peer(b, edge=True)
    usb.tick(820)
    assert len(edges) == 2
    usb.event(5, b"")
    resume = b.run("tusb_time_millis_api")
    if late:
        assert usb.complete(0x85) == media and usb.complete(0x86) == keys
    assert usb.control(0xa1, 1, 0x0103, 5, 6) == bytes([3])+bytes(5), "stale mouse button"
    assert usb.control(0xa1, 1, 0x0101, 5, 3) == bytes([1, 0, 0]), "stale media usage"
    assert usb.control(0xa1, 1, 0x0100, 6, 8) == bytes(8), "stale keyboard chord"
    usb.tick(resume + 1)
    assert failed_transfer(usb, 0x86) == bytes(8)
    first = failed_transfer(usb, 0x85)
    usb.tick(resume + 2)
    assert usb.complete(0x86) == bytes(8)
    assert usb.complete(0x85) == first
    usb.tick(resume + 3)
    second = failed_transfer(usb, 0x85)
    usb.tick(resume + 4)
    assert usb.complete(0x85) == second
    assert {first, second} == {bytes([3])+bytes(5), bytes([1, 0, 0])}
    usb.tick(resume + 5)
    assert 0x85 not in usb.armed and 0x86 not in usb.armed
    for delay, report in ((150, bytes([0, 0, 0x68])+bytes(5)), (230, bytes(8)),
                          (430, bytes([0, 0, 0x68])+bytes(5)), (510, bytes(8))):
        usb.tick(resume + delay)
        assert usb.complete(0x86) == report
        assert usb.control(0xa1, 1, 0x0100, 6, 8) == report
    usb.tick(resume + 2000)
    usb.tick(resume + 2250)
    assert usb.enumerate()[0] == 0x0df2054c


GUID_NAME = "DeviceInterfaceGUIDs\0".encode("utf-16-le")
GUID_LIST = "{CD1F1B79-799E-44AC-ADFC-A3F2090D1D4A}\0\0".encode("utf-16-le")


def windows_companion(usb):
    # Windows can fetch headers before it knows the size of the complete set.
    signature = usb.control(0x80, 6, 0x03ee, 0, 18)
    assert signature == bytes([18, 3]) + "MSFT100".encode("utf-16-le") + bytes([0x20, 0])
    config = usb.control(0x80, 6, 0x0200, 0, 512)
    index, companions = 0, []
    while index < len(config):
        length, kind = config[index:index+2]
        assert length >= 2 and index + length <= len(config)
        if kind == 4 and config[index+5] == 0xff:
            companions.append(config[index+2])
        index += length
    assert len(companions) == 1
    iface = companions[0]
    compat = usb.control(0xc0, signature[-2], 0, 4, 255)
    assert compat == pack("<IHHB7xBB8s14x", 40, 0x100, 4, 1, iface, 1, b"WINUSB")
    prop = usb.control(0xc1, signature[-2], iface, 5, 255)
    section = 14 + len(GUID_NAME) + len(GUID_LIST)
    assert prop == (pack("<IHHHIIH", 10+section, 0x100, 5, 1, section, 7, len(GUID_NAME))
                    + GUID_NAME + pack("<I", len(GUID_LIST)) + GUID_LIST)
    assert usb.control(0xc0, signature[-2], 0, 4, 16) == compat[:16]
    assert usb.control(0xc1, signature[-2], iface, 5, 10) == prop[:10]
    return iface


def replay(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    edges = observe_wake_pulse(b)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()

    def attributes():
        return [usb.control(0x80, 6, typ << 8, 0, 320)[7] for typ in (2, 7)]

    def press(mask=0, left=128, corrupt=False):
        raw = bytearray(75)
        raw[:7] = bytes([0xA1, 0x31, 1, left, 128, 128, 128])
        raw[10], raw[12] = 8, mask
        data = bytearray(sealed(raw))
        if corrupt:
            data[-1] ^= 1
        b.l2cap(0x42, data)

    for invalid in (2, 255):
        set_wake(usb, invalid)
    assert attributes() == [0x80, 0x80] and not b.run("tud_descriptor_bos_cb")
    usb.event(1, pack("<I", speed))
    assert not b.run("tud_mounted")
    windows_companion(usb)
    usb.enumerate()
    set_wake(usb, 1)
    assert attributes() == [0x80, 0x80]
    reenumerate(usb, 252)
    assert attributes() == [0xA0, 0xA0]
    # Windows requests BOS and the device-recipient set before SetConfiguration.
    usb.event(1, pack("<I", speed))
    assert not b.run("tud_mounted")
    assert usb.control(0x80, 6, 0x100, 0, 18)[2:4] == b"\x10\x02"
    assert usb.control(0x80, 6, 0x600, 0, 10)[2:4] == b"\x10\x02"
    bos = usb.control(0x80, 6, 0xF00, 0, 255)
    iface = windows_companion(usb)
    assert len(bos) == 33 and bos[-2:] == bytes([1, 0])
    total = int.from_bytes(bos[-4:-2], "little")
    desc = usb.control(0xC0, bos[-2], 0, 7, total)
    assert usb.control(0xC0, bos[-2], 0, 7, 10) == desc[:10]
    assert desc[:18] == pack("<HHIHHHBBH", 10, 0, 0x06030000, total, 8, 1, 0, 0, total-10)
    assert desc[18:34] == pack("<HHBBHHHHH", 8, 2, 1, 0, 70, 62, 4, 4, 48)
    assert desc[34:82].decode("utf-16-le") == "SelectiveSuspendEnabled\0"
    assert desc[82:88] == pack("<HI", 4, 1)
    property_size = 10 + len(GUID_NAME) + len(GUID_LIST)
    assert desc[88:] == (pack("<HHBBHHH8s8xHHHH", 8, 2, iface, 0, 28+property_size,
                              20, 3, b"WINUSB", property_size, 4, 7, len(GUID_NAME))
                         + GUID_NAME + pack("<H", len(GUID_LIST)) + GUID_LIST)
    assert total == len(desc)
    usb.enumerate()
    press(1)
    usb.tick(503)
    assert not edges
    usb.event(4, b"")  # Suspended without host permission.
    press(1)
    usb.tick(600)
    assert not edges
    usb.event(5, b"")
    usb.control(0, 3, 1, 0, 0)  # SET_FEATURE(DEVICE_REMOTE_WAKEUP)
    assert usb.control(0x80, 0, 0, 0, 2)[0] & 2
    usb.event(4, b"")
    press(left=0)
    press(1, corrupt=True)
    usb.tick(604)
    assert not edges
    press(1)
    press(0)  # Do not lose a short press inside the idle guard.
    usb.tick(605)
    assert not edges
    usb.tick(606)
    assert [entry[0] for entry in edges] == [1, 0]
    assert 1000 <= edges[1][1] - edges[0][1] <= 15000
    press(1)
    usb.tick(610)
    assert len(edges) == 2 and usb.attached
    usb.event(5, b"")
    usb.event(4, b"")  # A separate suspend cycle re-arms the feature.
    press(2)
    usb.tick(620)
    assert len(edges) == 4
    usb.event(5, b"")
    usb.control(0, 1, 1, 0, 0)  # CLEAR_FEATURE
    usb.event(4, b"")
    press(1)
    usb.tick(630)
    usb.event(5, b"")
    # A brief suspend never causes a delayed Bluetooth disconnect after resume.
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    assert not b.service(5000) and len(edges) == 4
    set_wake(usb, 0)
    reenumerate(usb, 5100)
    assert attributes() == [0x80, 0x80] and not b.run("tud_descriptor_bos_cb")
    print(
        f"ARM {'HS' if speed else 'FS'}: PS wake, host permissions, PHY pulse, descriptor switch and Windows audio/WinUSB descriptors passed"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    elf = parser.parse_args().elf
    for speed in (0, 2):
        replay(elf, speed)
        for late in (False, True):
            held_accessories(elf, speed, late)
        print(f"ARM {'HS' if speed else 'FS'}: retired mouse, keyboard and media releases, retries and wake strokes passed")
        for wake, allowed in ((False, False), (True, False), (True, True)):
            for next_model in (None, "standard", "edge"):
                peer_change_during_suspend(elf, speed, wake, allowed, next_model)
        print(f"ARM {'HS' if speed else 'FS'}: nine sleep/disconnect cases passed, including queued input and release retry")
