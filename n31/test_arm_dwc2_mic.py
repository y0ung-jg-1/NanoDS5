"""Drive missed microphone tokens through the N31 DWC2 ISR and the UAC class."""
import argparse
from struct import pack, unpack_from

from unicorn import UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R1

from test_arm_dwc2_fifo import BASE, DAINT, DIEPEMPMSK, GINTMSK, GINTSTS, GRSTCTL, Controller
from test_arm_mouse import SCRATCH, USBHost, exercise, negotiate, sealed

INCOMPLETE, EPINT = 1 << 20, 1 << 18
ENABLED, DISABLE = 1 << 31, 1 << 30
EVEN, ODD = 1 << 28, 1 << 29


class MicHost(USBHost):
    def dcd(self, cpu, address, size, name):
        arg = cpu.reg_read(UC_ARM_REG_R1)
        if name in ("edpt_xfer", "edpt_iso_alloc") and arg == 0x81:
            return  # execute the compiled DWC2 driver
        if name == "edpt_iso_activate" and cpu.mem_read(arg+2, 1)[0] == 0x81:
            return
        super().dcd(cpu, address, size, name)


def run(elf, speed):
    c = Controller(elf)
    c.ep, c.reg = 1, 0x920
    b = c.board

    def flush(cpu, access, addr, size, value, user):
        if value & (1 << 5) and (value >> 6) & 31 == 1:
            c.staged.clear()
            c.set(c.reg+0x18, 49)

    b.cpu.hook_add(UC_HOOK_MEM_WRITE, flush, begin=BASE+GRSTCTL, end=BASE+GRSTCTL+3)
    host = MicHost(b, speed)
    assert host.enumerate() == (0x4002cafe, 1)
    negotiate(b, 15, 0, 0)
    exercise(b)
    host.tick(1)
    host.tick(251)
    assert host.enumerate() == (0x0ce6054c, 5)
    b.run("ds5_link_mtu", 548)

    # Begin one microframe before rollover. DSTS enum speed uses DWC2 values.
    start = 0x3fff
    ticks = 8 if speed == 2 else 1

    def clock(delta):
        c.set(0x808, (((start+delta) & 0x3fff) << 8) | (0 if speed == 2 else 2))

    def irq(bits, epbits=0):
        c.set(GINTSTS, bits)
        c.set(DAINT, 2 if epbits else 0)
        c.set(c.reg+8, epbits)
        b.run("dcd_int_handler", 0)
        b.run("tud_task_ext", 0, 0)

    def consume(extra_irq=0):
        # The host accepted the current FIFO and the core released the endpoint.
        audio = bytes(c.staged)
        c.staged.clear()
        c.set(c.reg+0x18, 49)
        c.set(c.reg, c.get(c.reg) & ~(ENABLED | ODD | EVEN))
        irq(EPINT | extra_irq, 1)
        return audio

    clock(0)
    host.control(1, 11, 1, 3, 0)
    assert c.get(GINTMSK) & INCOMPLETE
    assert c.staged == bytes(192)
    for block in range(5):
        b.l2cap(0x42, sealed(bytes([0xa1,0x31,2])+bytes(72)))
        assert b.run("ds5_capture_work", SCRATCH+128)
        mono = range(1000+480*block, 1480+480*block)
        b.cpu.mem_write(SCRATCH+512, pack("<480h", *mono))
        b.run("ds5_capture_result", SCRATCH+128, SCRATCH+512)
    assert consume() == bytes(192)
    assert unpack_from("<h", c.staged)[0] == 1000

    for slot in range(4):
        original = bytes(c.staged)
        first = unpack_from("<h", original)[0]
        for delta in range(1, ticks):
            clock(slot*ticks+delta)
            c.set(c.reg, c.get(c.reg) & ~(EVEN | ODD))
            irq(INCOMPLETE)
            assert c.get(c.reg) & (EVEN if (start+slot*ticks+delta) & 1 else ODD)
            assert c.get(c.reg+0x10) == (1 << 19) | len(original)
            assert bytes(c.staged) == original
        clock((slot+1)*ticks)
        irq(INCOMPLETE)
        assert c.get(c.reg) & DISABLE
        # Leave endpoint disable pending while servicing a new HID report.
        stamp = 1000 + 4*slot
        host.touch(stamp, 20, 50)
        for t in range(3):
            host.tick(stamp+t)
            if unpack_from("<I", host.complete(0x83), 28)[0] == stamp:
                break
        else:
            raise AssertionError("gamepad report missing during mic endpoint disable")
        irq(INCOMPLETE)
        assert bytes(c.staged) == original
        c.set(c.reg, c.get(c.reg) & ~(ENABLED | DISABLE | ODD | EVEN | (1 << 27)))
        irq(EPINT, 3 if slot & 1 else 2)
        assert c.get(c.reg) & ENABLED
        expected = b"".join(pack("<hh", n, n) for n in range(first+48, first+96))
        assert bytes(c.staged) == expected
        # A stale disabled interrupt by itself must not release another packet.
        saved = bytes(c.staged)
        irq(EPINT, 2)
        assert bytes(c.staged) == saved
    last = bytes(c.staged)
    assert consume(INCOMPLETE) == last and unpack_from("<h", c.staged)[0] == 1240
    # Recover before expiry, including a packet still waiting for TX FIFO space.
    if speed == 2:
        c.staged.clear()
        c.set(c.reg+0x18, 0)
        c.set(c.reg, c.get(c.reg) & ~(ENABLED | ODD | EVEN))
        irq(EPINT, 1)
        assert not c.staged and c.get(DIEPEMPMSK) & 2
        clock(4*ticks+2)
        irq(INCOMPLETE)
        c.set(c.reg+0x18, 49)
        c.poll_tx()
        first = unpack_from("<h", c.staged)[0]
        assert first == 1288 and len(c.staged) == 192
        assert unpack_from("<h", consume())[0] == first
        expected = b"".join(pack("<hh", n, n) for n in range(first+48, first+96))
        assert bytes(c.staged) == expected

    # Closing a stream purges the actual FIFO before the control status stage.
    clock(6*ticks)
    c.set(0x808, c.get(0x808) | 1)
    irq(INCOMPLETE)
    assert not (c.get(c.reg) & DISABLE)
    clock(6*ticks)
    irq(INCOMPLETE)
    assert c.get(c.reg) & DISABLE
    c.set(c.reg+8, 2)  # hardware acknowledges the outstanding disable
    assert any(c.staged)
    host.event(6, pack("<BBHHH", 1, 11, 0, 3, 0))
    assert not c.staged and not (c.get(c.reg) & ENABLED)
    assert host.complete(0x80) == b""
    assert host.control(0x81, 10, 0, 3, 1) == bytes([0])
    irq(EPINT, 2)
    assert not c.staged and not (c.get(c.reg) & ENABLED)
    host.control(1, 11, 1, 3, 0)
    assert c.staged == bytes(192)

    # SET_INTERFACE can overtake the disabled IRQ. No second NAK is needed.
    clock(7*ticks)
    irq(INCOMPLETE)
    assert c.get(c.reg) & DISABLE
    c.set(c.reg+8, 2)
    c.set(c.reg, c.get(c.reg) | ENABLED)
    host.control(1, 11, 1, 3, 0)
    assert c.staged == bytes(192) and (c.get(c.reg) & ENABLED)
    irq(EPINT, 2)
    assert len(c.staged) == 192
    # Closing while the FIFO is full must also cancel the deferred TXFE write.
    c.staged.clear()
    c.set(c.reg+0x18, 0)
    c.set(c.reg, c.get(c.reg) & ~ENABLED)
    irq(EPINT, 1)
    assert c.get(DIEPEMPMSK) & 2 and not c.staged
    c.set(c.reg+8, (1 << 6) | 2)
    host.control(1, 11, 0, 3, 0)
    assert not (c.get(DIEPEMPMSK) & 2)
    c.poll_tx()
    assert not c.staged
    print(f"ARM {('HS' if speed == 2 else 'FS')}: four lost mic slots across wrap; fresh PCM, HID and successful capture resumed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        run(args.elf, speed)
