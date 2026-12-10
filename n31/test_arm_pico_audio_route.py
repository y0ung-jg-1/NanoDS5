"""Compare queued NanoOS playback reports to the pinned Pico wire format after route changes."""
import argparse
import ctypes
from pathlib import Path
from struct import pack
import subprocess
from tempfile import TemporaryDirectory

from unicorn import UC_HOOK_CODE

from test_arm_mouse import USBHost
from test_arm_speaker import input_report
from test_arm_transport import Board, SCRATCH, connect_peer, negotiate, reassemble, sealed


def reference(repo, tmp):
    src = subprocess.check_output(
        ["git", "-C", repo, "show", "5ecd384bff9e411a633fb8a93793be1ef8c44dad:src/audio.cpp"], text=True)
    sizes = src[src.index("#define SAMPLE_SIZE"):src.index("// #define VOLUME_GAIN")]
    funcs = []
    for name in ("audio_send_single", "audio_send_double", "audio_send_haptics_only"):
        start = src.index("static void __not_in_flash_func("+name+")")
        funcs.append(src[start:src.index("\n}", start)+2])
    code = """
#include <cstdint>
#include <cstring>
#define __not_in_flash_func(f) f
struct Config_body { uint8_t mic_select=0, audio_buffer_length=48, speaker_select=0; };
static Config_body config;
static const Config_body &get_config(){return config;}
static uint8_t reportSeqCounter,packetCounter;
static bool mic_active=false,plug_headset=false;
static uint8_t *out;
static void bt_write(const uint8_t *p,unsigned n){memcpy(out,p,n);}
""" + sizes + "\n".join(funcs) + """
extern "C" void set_buffer_length(int value){config.audio_buffer_length=value;}
extern "C" void reset_counters(){reportSeqCounter=packetCounter=0;}
extern "C" void report(int frames,int speaker,int headphones,const uint8_t *h,const uint8_t *s,uint8_t *dst){
    config.speaker_select=speaker?0:3; plug_headset=headphones; out=dst;
    if (!speaker) audio_send_haptics_only(h,frames==2);
    else if (frames==2) audio_send_double(h,s); else audio_send_single(h,s);
}
"""
    path = tmp / "audio.cpp"
    path.write_text(code)
    lib = tmp / "audio.so"
    subprocess.run(["c++","-std=c++17","-shared","-fPIC",str(path),"-o",str(lib)],check=True)
    return ctypes.CDLL(str(lib))


def replay(elf, oracle, check_routes):
    b = Board(elf)
    usb = USBHost(b, 2)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    b.run("ds5_link_mtu", 548)
    usb.control(1, 11, 1, 2, 0)
    tag = 0
    uploaded = 0
    transmitted = 0
    counts = {}
    counter = 0

    def count(*_):
        nonlocal counter
        counter += 1

    def configure(speaker, frames, buffer_length):
        cfg = bytearray(usb.control(0xa1,1,0x3f7,0,32)[1:])
        cfg[11] = buffer_length
        cfg[16] = speaker
        cfg[22] = int(frames==1)
        usb.control(0x21,9,0x3f6,0,33,b"\xf6\x01"+cfg)
        oracle.set_buffer_length(buffer_length)

    def sample(index):
        # Independently recognizable left and right haptic waveforms.
        step = index // 16
        return 256*(1+(step*3)%110), -256*(2+(step*5)%109)

    def upload(end):
        nonlocal uploaded
        while uploaded < end:
            pcm = b"".join(pack("<hhhh", 1000, -2000, *sample(i)) for i in range(uploaded,uploaded+48))
            usb.complete(2, pcm)
            uploaded += 48

    def queue(frames, encode=True, silent_prefix=None):
        nonlocal tag
        opus = b""
        for _ in range(frames):
            upload((tag+1)*512)
            if encode:
                pcm = b.run("ds5_codec_work", SCRATCH)
                assert pcm
                if silent_prefix is not None:
                    expected = bytes(4*silent_prefix) + pack("<hh", 1000, -2000)*(512-silent_prefix)
                    assert bytes(b.cpu.mem_read(pcm, len(expected))) == expected
                # Distinct, nonzero encoder payloads make reordering and padding visible.
                data = bytes((n+tag*19) & 255 for n in range(200))
                b.cpu.mem_write(SCRATCH+8, data)
                assert b.run("ds5_codec_result", SCRATCH)
                opus += data
            tag += 1
        return opus

    def receive(frames, speaker, phones, opus):
        nonlocal counter, transmitted
        size = (399 if frames==1 else 548) if speaker else 143
        b.fifo_space = 1024
        hook = b.cpu.hook_add(UC_HOOK_CODE,count)
        b.cpu.ctl_flush_tb()
        counter = 0
        wire = b.service()
        b.cpu.hook_del(hook)
        counts.setdefault((size,frames),[]).append(counter)
        b.give_credit(1)
        for _ in range((size+4+26)//27-1):
            b.fifo_space = 1024
            wire += b.service()
            b.give_credit(1)
        actual = reassemble(wire,size)
        assert actual == sealed(actual[:-4])
        raw = ctypes.create_string_buffer(size-1)
        haptics = bytes(int(v*127/32768) & 255 for i in range(transmitted,transmitted+512*frames,16)
                        for v in sample(i))
        transmitted += 512*frames
        oracle.report(frames,int(speaker),int(phones),haptics,opus,raw)
        expected = sealed(b"\xa2"+raw.raw[:-4])
        if expected!=actual:
            i = next(i for i in range(size) if expected[i]!=actual[i])
            raise AssertionError((tag, size, i, hex(expected[i]), hex(actual[i])))

    for frames in (1,2):
        configure(0,frames,48)
        input_report(b,20,True)
        data = queue(frames)
        if check_routes:
            # Valid basic HID input has no headset bit. It can arrive between
            # encoding the front channels and transmitting the queued packet.
            b.l2cap(0x42,b"\xa1\x01"+bytes(9))
            bad = bytearray(sealed(bytes([0xa1,0x31,1])+bytes(72)))
            bad[-1] ^= 1
            b.l2cap(0x42,bad)
        receive(frames,True,True,data)
        data = queue(frames)
        input_report(b,21,False)
        receive(frames,True,False,data)
        data = queue(frames)
        configure(2,frames,73)
        receive(frames,True,True,data)
        data = queue(frames)
        input_report(b,22,True)
        configure(1,frames,128)
        receive(frames,True,False,data)
        queue(frames)
        configure(3,frames,16)
        receive(frames,False,False,b"")
        queue(frames,False)
        configure(0,frames,48)
        receive(frames,False,False,b"")
        receive(frames,True,True,queue(frames))
    b.run("link_clear")
    usb.tick(1000)
    assert not usb.attached
    connect_peer(b, edge=True)
    usb.tick(1250)
    assert usb.enumerate()[0] == 0x0df2054c
    usb.control(1, 11, 1, 2, 0)
    b.l2cap(0x42,b"\xa1\x01"+bytes(9))
    # New controller with unknown jack state must use its own speaker.
    oracle.reset_counters()
    uploaded = transmitted = tag = 0
    receive(2,True,False,queue(2))
    # Retire an in-flight encode with the next frame partly recorded. Keep
    # its rear channels and silence the pre-enable prefix of the next PCM bank.
    configure(0,1,48)
    queue(1,False)
    old_job = SCRATCH+0x1000
    assert b.run("ds5_codec_work",old_job)
    configure(3,1,48)
    upload(tag*512+200)
    prefix = uploaded-tag*512
    configure(0,1,48)
    assert not b.run("ds5_codec_current",old_job)
    assert not b.run("ds5_codec_result",old_job)
    receive(1,False,False,b"")
    receive(1,True,False,queue(1,silent_prefix=prefix))
    for (size,frames), values in sorted(counts.items()):
        print(f"{size} bytes, {frames} frame(s): {min(values)}..{max(values)} ARM instructions through first H4 fragment")
    print("17 queued Bluetooth playback reports matched Pico, including payload, route, counters, padding and CRC")


def reconnect_streams(elf, speed, vendor):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == 0x0ce6054c
    epoch = b.run("ds5_link_epoch")
    b.run("ds5_link_mtu", 548)
    for interface in (2, 3):
        usb.control(1, 11, 1, interface, 0)
    assert b.run("ds5_link_audio_flags") == 0x83
    pcm = pack("<4h", 1000, -2000, 3000, -4000) * 48
    for _ in range(11):
        usb.complete(2, pcm)
    speaker_job, mic_job = SCRATCH + 0x1000, SCRATCH + 0x2000
    mic_packet = sealed(bytes([0xa1, 0x31, 2, 0]) + bytes(71))
    b.l2cap(0x42, mic_packet)
    assert b.run("ds5_codec_work", speaker_job) and b.run("ds5_codec_current", speaker_job)
    assert b.run("ds5_capture_work", mic_job) and b.run("ds5_capture_current", mic_job)
    if vendor:
        usb.control(0x41, 2, 0xf6, 4, 1, b"\x03")
    else:
        usb.control(0x21, 9, 0x03f6, 0, 2, b"\xf6\x03")
    usb.tick(252)
    assert not usb.attached
    assert b.run("ds5_link_audio_flags") == 0x80, "audio stayed active during USB detach"
    assert not b.run("ds5_codec_current", speaker_job) and not b.run("ds5_capture_current", mic_job)
    # Completions from the retired endpoints can still be in TinyUSB's queue.
    usb.complete(2, pcm)
    usb.complete(0x81)
    assert 2 not in usb.armed and 0x81 not in usb.armed
    usb.tick(502)
    assert usb.enumerate()[0] == 0x0ce6054c and b.run("ds5_link_epoch") == epoch
    for interface in (2, 3):
        assert usb.control(0x81, 10, 0, interface, 1) == bytes([0])
        usb.control(1, 11, 1, interface, 0)
    assert b.run("ds5_link_audio_flags") == 0x83
    for _ in range(11):
        usb.complete(2, pcm)
    b.l2cap(0x42, mic_packet)
    assert b.run("ds5_codec_work", SCRATCH + 0x3000) and b.run("ds5_capture_work", SCRATCH + 0x4000)
    assert not b.run("ds5_codec_current", speaker_job) and not b.run("ds5_capture_current", mic_job)
    assert usb.complete(0x81) == bytes(192)
    assert 2 in usb.armed and 0x81 in usb.armed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("pico_repo",type=Path)
    parser.add_argument("--steady",action="store_true",help="benchmark without interleaved basic reports")
    args = parser.parse_args()
    with TemporaryDirectory() as tmp:
        replay(args.elf,reference(args.pico_repo,Path(tmp)),not args.steady)
    for speed in (0, 2):
        for vendor in (False, True):
            reconnect_streams(args.elf, speed, vendor)
    print("Active duplex audio stopped on both USB reconnect commands and reopened at FS and HS")
