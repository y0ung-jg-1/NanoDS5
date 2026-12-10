"""Exercise peer-initiated teardown, re-page and inquiry under UART and HCI backpressure."""
import argparse
from struct import pack

from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_PC

from test_arm_mouse import USBHost
from test_arm_transport import Board, SCRATCH, TIMER, connect_peer, negotiate

DISCONNECT = bytes.fromhex("01 06 04 03 11 00 13")
INQUIRY = bytes.fromhex("01 01 04 05 33 8b 9e 08 00")


def prepare(elf, speed, edge=False):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == (0x0df2054c if edge else 0x0ce6054c)
    usb.tick(252)
    usb.complete(0x83)
    b.cpu.mem_write(SCRATCH, bytes(range(47)))
    assert b.run("ds5_link_queue", b.run("ds5_link_epoch"), SCRATCH, 47)
    return b, usb


def credit(b, count):
    b.receive(bytes([4, 0x0e, 3, count, 0, 0]))


def lost(b, handle=17, status=0):
    b.receive(bytes([4, 5, 4]) + pack("<BHB", status, handle, 0x13))


def run(elf, speed, edge, inquiry, early, timeout=False):
    ref, _ = prepare(elf, speed, edge)
    first_acl = ref.service()
    assert first_acl[:5] == bytes.fromhex("02 11 20 1b 00")
    b, usb = prepare(elf, speed, edge)
    credit(b, 0)
    b.fifo_space = 3
    assert b.service() == first_acl[:3]
    # The unbonded peer closes HID. The real signalling handler tears down
    # its ACL and schedules discovery using this image's peer configuration.
    b.l2cap(1, pack("<BBHHH", 6, 7, 4, 0x42, 0x61))
    symbol = "default_target" if "default_target" in b.symbols else "cfg_addr"
    peer = bytes(b.cpu.mem_read(b.symbols[symbol], 6))
    assert inquiry == (not any(peer))
    assert not b.take()
    usb.tick(253)
    usb.tick(503)
    assert usb.enumerate()[0] == 0x4002cafe
    assert usb.control(0x80, 6, 0x0100, 0, 18)[0] == 18
    # A different handle or a failed disconnect never releases the queued search.
    lost(b, handle=18)
    lost(b, status=0x0c)
    if early:
        lost(b)
    b.cpu.mem_write(TIMER+0x84, pack("<I", 7_000_000))
    b.run("bt_service", budget=12000)
    assert not b.service(7000)
    for i in range(3, len(first_acl)):
        b.fifo_space = 1
        assert b.service(7000) == first_acl[i:i+1]
    b.fifo_space = 32
    assert not b.service(7000)
    b.fifo_space = 0
    credit(b, 1)
    assert not b.service(7000)
    if not early:
        for i in range(len(DISCONNECT)):
            b.fifo_space = 1
            if i == 2:
                b.cpu.mem_write(TIMER+0x84, pack("<I", 13_000_000))
                b.run("bt_service", budget=12000)
            assert b.service(13000) == DISCONNECT[i:i+1]
        credit(b, 1)
        if timeout:
            for us in (17_999_999, 18_000_000):
                b.cpu.mem_write(TIMER+0x84, pack("<I", us))
                b.run("bt_service", budget=12000)
                assert not b.take()
                if us == 17_999_999:
                    b.fifo_space = 1
                    assert not b.service(us//1000)
                    b.fifo_space = 0
        else:
            lost(b)
    # The next page or inquiry may itself encounter a one-byte FIFO.
    expected = INQUIRY if inquiry else bytes.fromhex("01 05 04 0d") + peer + bytes.fromhex("18 cc 01 00 00 00 01")
    for byte in expected:
        b.fifo_space = 1
        assert b.service(18000) == bytes([byte])
    b.fifo_space = 32
    assert not b.service(18000)


def measure(elf, baseline=False):
    b, _ = prepare(elf, 2)
    credit(b, 0)
    b.fifo_space = 3
    assert b.service() == bytes.fromhex("02 11 20")
    request = pack("<BBHHH", 6, 7, 4, 0x42, 0x61)
    b.rx.extend(bytes([2]) + pack("<HHHH", 0x2011, 4+len(request), len(request), 1) + request)
    count = 0

    def instruction(*_):
        nonlocal count
        count += 1

    b.cpu.hook_add(UC_HOOK_CODE, instruction)
    b.cpu.ctl_flush_tb()
    try:
        b.run("bt_service", budget=200000)
    except AssertionError:
        if not baseline or count != 200000:
            raise
        start = b.symbols["tx_blocking"] & ~1
        end = min(v & ~1 for k, v in b.symbols.items() if not k.startswith("$") and (v & ~1) > start)
        assert start <= b.cpu.reg_read(UC_ARM_REG_PC) < end
        print("Baseline still polling the full FIFO after 200000 ARM instructions")
    else:
        assert not b.rx
        print(f"bt_service returned after {count} ARM instructions with the FIFO still full")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("inquiry_elf", help="same profile built without a preferred peer")
    parser.add_argument("--baseline", help="optional earlier ELF for the FIFO stall comparison")
    args = parser.parse_args()
    if args.baseline:
        measure(args.baseline, baseline=True)
    measure(args.elf)
    for speed in (0, 2):
        for edge in (False, True):
            for inquiry in (False, True):
                for early, timeout in ((True, False), (False, False), (False, True)):
                    run(args.inquiry_elf if inquiry else args.elf, speed, edge, inquiry, early, timeout)
        print(f"{'HS' if speed else 'FS'}: USB remained usable, complete ACL fragment, "
              "disconnect and page/inquiry ordered; early loss, withheld command credits and timeout passed")
