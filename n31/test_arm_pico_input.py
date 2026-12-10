"""Compare full enhanced USB reports at the Nano's ARM endpoint to Pico's pinned callbacks."""
import argparse
import ctypes as C
from pathlib import Path
import random
import subprocess
import tempfile

from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate, sealed

PIN = "5ecd384bff9e411a633fb8a93793be1ef8c44dad"
IDENTITY = bytes(range(28))


def reference(repo, directory):
    def source(name):
        return subprocess.check_output(["git", "-C", repo, "show", f"{PIN}:src/{name}"],text=True)

    for name in ("button_remap.cpp","button_utils.cpp","button_remap.h","button_utils.h","touchpad_mouse.h"):
        (directory/name).write_text(source(name))
    types = source("utils.h")
    types = types[types.index("enum PowerState"):types.index("inline void print_hex")]
    (directory/"utils.h").write_text("#pragma once\n#include <cstdint>\n"+types)
    (directory/"config.h").write_text("""
#pragma once
#include "button_remap.h"
struct Button { uint8_t button_remap[BUTTON_REMAP_COUNT]; };
Button& get_button();
""")
    mouse = source("touchpad_mouse.cpp")
    (directory/"mouse.inc").write_text(mouse[mouse.index("namespace {"):mouse.index("#endif // ENABLE_WAKE_HID")])
    main = source("main.cpp")
    callbacks = main[main.index("USBGetStateData interrupt_in_data"):main.index("// Invoked when received GET_REPORT")]
    (directory/"callbacks.inc").write_text(callbacks)
    (directory/"oracle.cpp").write_text("""
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include "utils.h"
#include "config.h"
#include "touchpad_mouse.h"
static_assert(sizeof(USBGetStateData)==63);
static bool usb_keyboard_only,usb_reconfiguring;
static struct {
    unsigned polling_rate_mode=3;
    bool sleep_on_dock,disconnect_on_dock;
    unsigned touchpad_mouse=0,touchpad_mouse_speed=10,touchpad_mouse_scroll_speed=10,
             touchpad_mouse_accel=3,touchpad_mouse_scroll_invert=0,touchpad_mouse_tap_disable=0;
} config;
static const auto& get_config() { return config; }
Button& get_button() { static Button b{}; return b; }
enum CHANNEL_TYPE { INTERRUPT, CONTROL };
#define __not_in_flash_func(name) name
static void set_headset(bool) {}
static void update_state(const SetStateData&) {}
static uint64_t time_us_64() { return 0; }
static void trigger_host_sleep() {}
static void bt_disconnect() {}
static void wake_on_bt_input(const uint8_t*,unsigned) {}
static void mic_add_queue(const uint8_t*,unsigned) {}
static void button_shortcut_tick(const USBGetStateData&) {}
using absolute_time_t=uint64_t;
static constexpr absolute_time_t nil_time=0;
static uint32_t clock_ms;
static absolute_time_t get_absolute_time() { return clock_ms; }
static uint32_t to_ms_since_boot(absolute_time_t t) { return t; }
static absolute_time_t make_timeout_time_ms(unsigned ms) { return clock_ms+ms; }
static bool time_reached(absolute_time_t t) { return clock_ms>=t; }
static bool tud_mounted() { return true; }
static bool tud_suspended() { return false; }
static bool tud_hid_n_ready(unsigned) { return true; }
static bool tud_hid_n_report(unsigned,uint8_t,const uint8_t*,unsigned) { return true; }
#include "mouse.inc"
extern "C" void mount_mouse(unsigned mode) {
    config.touchpad_mouse=mode;
    touchpad_mouse_on_usb_mount();
}
static bool tud_hid_ready() { return true; }
static uint8_t* destination;
static bool tud_hid_report(uint8_t id,const void* data,unsigned size) {
    assert(destination && id==1 && size==63);
    destination[0]=id;
    memcpy(destination+1,data,size);
    destination=nullptr;
    return true;
}
#include "callbacks.inc"
extern "C" void pico_report(uint8_t* packet,const uint8_t* map,uint8_t* result) {
    memcpy(get_button().button_remap,map,BUTTON_REMAP_COUNT);
    clock_ms+=4;
    destination=result;
    on_bt_data(INTERRUPT,packet,79);
    interrupt_loop();
    assert(!destination);
}
""")
    lib = directory/"oracle.so"
    subprocess.run(["c++","-std=c++20","-O2","-DENABLE_WAKE_HID","-ffp-contract=off","-fPIC","-shared",directory/"oracle.cpp",
                    directory/"button_utils.cpp",directory/"button_remap.cpp","-o",lib],check=True)
    module = C.CDLL(str(lib))
    pico = module.pico_report
    pico.argtypes = (C.c_char_p,C.c_char_p,C.c_void_p)
    pico.restype = None
    return module


def replay(elf, pico, speed, edge):
    pico.mount_mouse(0)
    b = Board(elf)
    usb = USBHost(b,speed)
    usb.enumerate()
    negotiate(b,15,0,0)
    connect_peer(b,edge=edge)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == (0x0df2054c if edge else 0x0ce6054c)
    usb.tick(252)
    usb.complete(0x83)
    rng = random.Random(3217)
    count = delivered = 0
    expected = C.create_string_buffer(64)

    def configure(mapping):
        report = b"\xfa"+mapping
        usb.control(0x21,9,0x03fa,0,len(report),report)
        assert usb.control(0xa1,1,0x03fa,0,29) == report

    def send(mapping, buttons, *, fixed_contacts=False):
        nonlocal count
        body = bytearray(rng.randbytes(75))
        body[:3] = bytes([0xa1,0x31,(count << 4 & 255)|1])
        body[10:13] = buttons.to_bytes(3,"little")
        if fixed_contacts:
            body[35],body[39] = 7,0x80  # one sliding finger, independent of button remapping
        packet = bytes(sealed(body))
        pico.pico_report(packet,bytes(mapping),expected)
        b.l2cap(0x42,packet)
        count += 1
        return bytes(expected)

    def receive(want):
        nonlocal delivered
        actual = usb.complete(0x83)
        assert actual == want, (count,actual.hex(),want.hex())
        delivered += 1

    def sample(mapping, buttons):
        receive(send(mapping, buttons))

    for source in range(27):
        for target in range(28):
            mapping = bytearray(IDENTITY)
            mapping[source] = target
            configure(mapping)
            # Each source alone and with all other digital buttons (including
            # the reserved bit), plus varying axes, touches and sensor data.
            single = source if source<8 else 8 | (1 << (source-4+(source>=23)))
            sample(mapping,single)
            sample(mapping,0xfffff0 | (source & 7))
    for _ in range(100):
        mapping = bytes(rng.randrange(28) for _ in range(28))
        configure(mapping)
        for _ in range(8):
            sample(mapping,rng.getrandbits(24))
    # Hold the endpoint busy. Changing the physical source of square does
    # not release it. Crossing neutral must still preserve release and press.
    mapping = bytearray(IDENTITY)
    mapping[10] = mapping[11] = 8  # circle and triangle -> square
    mapping[9] = 27                # disable cross
    configure(mapping)
    sample(mapping,8)
    burst = [0x88,0x48,0x68,0x28,0xc8,8]
    wanted = [send(mapping,buttons,fixed_contacts=True) for buttons in burst]
    # First report was already submitted. Keep only subsequent digital edges.
    for index in (0,3,4,5):
        receive(wanted[index])
    assert 0x83 not in usb.armed
    # When the only intermediate changes map to the same square, completion
    # still delivers the latest sticks, timestamps and touch coordinates.
    first = send(mapping,0x48,fixed_contacts=True)
    send(mapping,0x88,fixed_contacts=True)
    latest = send(mapping,0xc8,fixed_contacts=True)
    receive(first)
    receive(latest)
    assert 0x83 not in usb.armed
    # Run the Pico touchpad filter followed by its remapper. Pad -> triangle
    # exposes reversed filter order: an exclusive click must not become triangle.
    mapping = bytearray(IDENTITY)
    mapping[21] = 11
    mapping[8] = 21
    configure(mapping)
    coalesced = 3  # the two endpoint-busy bursts above
    for mode in (1,2):
        config = bytearray(usb.control(0xa1,1,0x03f7,0,32))
        config[0] = 1
        config[26] = mode
        usb.control(0x21,9,0x03f6,0,33,bytes([0xf6])+config)
        usb.control(0x21,9,0x03f6,0,2,b"\xf6\x03")
        at = 1000*mode
        usb.tick(at)
        usb.tick(at+250)
        assert usb.enumerate()[1] == 6
        usb.tick(at+251)
        usb.complete(0x83)
        pico.mount_mouse(mode)
        # Toggle with PS + pad twice and test both original and remapped clicks.
        for buttons in (8,0x20008,8,0x30008,0x20008,8,0x20008,8,0x18,0x30008,8,0x18,0x20008,8):
            sample(mapping,buttons)
            if 0x85 in usb.armed:
                usb.complete(0x85)
        # While the gamepad pipe is busy, a physical pad click can map
        # to triangle (shared) or disappear (exclusive). Compare the last
        # full report of every visible transition, including changing axes.
        wanted = [send(mapping, buttons, fixed_contacts=mode == 1)
                  for buttons in (8, 0x20008, 0x20008, 8, 8)]
        assert usb.control(0xa1, 1, 0x0101, 0, 64) == wanted[-1]
        assert bool(wanted[2][8] & 0x80) == (mode == 1)
        indices = (0, 2, 4) if mode == 1 else (0, 4)
        for index in indices:
            receive(wanted[index])
        assert 0x83 not in usb.armed
        coalesced += len(wanted) - len(indices)
    assert delivered == count - coalesced
    print(f"{'HS' if speed else 'FS'} {'Edge' if edge else 'standard'}: {delivered} full USB reports matched Pico")
    return delivered


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("pico_repo")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temp:
        oracle = reference(args.pico_repo,Path(temp))
        print(sum(replay(args.elf,oracle,speed,edge) for speed in (0,2) for edge in (False,True)),
              "complete reports matched")
