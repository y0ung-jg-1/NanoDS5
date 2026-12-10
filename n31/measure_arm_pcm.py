"""Count foreground ARM instructions for a 48-frame USB playback packet."""

import argparse
from struct import pack
from unicorn import UC_HOOK_CODE

from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import Board, SCRATCH, connect_peer, exercise, negotiate


def measure(elf):
    board = Board(elf)
    negotiate(board, 15, 0, 0)
    exercise(board)
    board.run("ds5_link_mtu", 548)
    sample = pack("<4h", 350, -505, 701, -12001)
    steps = 0

    def instruction(*_):
        nonlocal steps
        steps += 1

    board.cpu.hook_add(UC_HOOK_CODE, instruction)
    board.cpu.ctl_flush_tb()
    for offset in (0, 464, 488):
        board.run("ds5_link_playback", 0)
        board.run("ds5_link_playback", 1)
        board.cpu.mem_write(SCRATCH, sample * 512)
        if offset:
            board.run("ds5_link_pcm", SCRATCH, offset * 8)
        steps = 0
        board.run("ds5_link_pcm", SCRATCH, 48 * 8)
        print(f"offset {offset}, 48 frames: {steps} instructions")
        steps = 0
        ready = board.run("ds5_codec_work", SCRATCH)
        assert bool(ready) == (offset + 48 >= 512)
        if ready:
            # Older images copied the samples after the job tag and returned true.
            pcm = SCRATCH + 8 if ready == 1 else ready
            print(f"offset {offset}, acquire stereo PCM: {steps} instructions")
            assert bytes(board.cpu.mem_read(pcm, 2048)) == sample[:4] * 512


def interleave(elf, speed):
    board = Board(elf)
    usb = USBHost(board, speed)
    usb.enumerate()
    negotiate(board, 15, 0, 0)
    connect_peer(board)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == 0x0CE6054C
    usb.tick(252)
    usb.complete(0x83)
    board.run("ds5_link_mtu", 548)
    usb.control(1, 11, 1, 2, 0)
    steps = 0

    def instruction(*_):
        nonlocal steps
        steps += 1

    board.cpu.hook_add(UC_HOOK_CODE, instruction)
    board.cpu.ctl_flush_tb()
    boundaries = []
    for i in range(32):
        # Queue radio bytes before the USB completion, as when both are ready
        # in the same foreground pass. Count through the return of bt_service.
        board.rx.extend(frame(i))
        steps = 0
        usb.complete(2, pack("<4h", 350, -505, 701, -12001) * 48)
        board.run("bt_service")
        if (48 * i) % 512 + 48 >= 512:
            boundaries.append(steps)
        assert not board.rx
        report = usb.complete(0x83)
        assert (report[1], report[8]) == (i + 1, 0x88 if i & 1 else 8)
    print(f"USB speed {speed}, 32 ordered inputs, frame boundaries: {boundaries}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    elf = parser.parse_args().elf
    measure(elf)
    for speed in (0, 2):
        interleave(elf, speed)
