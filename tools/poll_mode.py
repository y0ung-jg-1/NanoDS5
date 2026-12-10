"""Read the nano's USB interval or apply a DS5Dongle v5 polling mode.

Requires PyUSB and a libusb backend (libusb-package also works on macOS).
Only sends commands when a mode is explicitly given.
"""
import argparse
import errno
import time

import usb.core
import usb.util

try:
    from libusb_package import find
except ImportError:
    from usb.core import find


MODES = ("250 Hz", "500 Hz", "1000 Hz", "real-time")
READ = 0xC1
WRITE = 0x41


def bridges():
    for dev in find(find_all=True, idVendor=0x054C):
        if dev.idProduct in (0x0CE6, 0x0DF2) and dev.manufacturer == "NanoApps":
            yield dev


def interfaces(dev):
    cfg = dev.get_active_configuration()
    pad = cfg[(0, 0)]
    if pad.bInterfaceClass != 3:
        raise ValueError("Missing gamepad HID interface")
    companion = next((iface for iface in cfg if iface.bInterfaceClass == 0xFF), None)
    if companion is None:
        raise ValueError("Missing configuration interface")
    intervals = {}
    for ep in pad:
        if usb.util.endpoint_type(ep.bmAttributes) == usb.util.ENDPOINT_TYPE_INTR:
            # High speed uses exponents in units of 125 us. Full speed uses ms.
            if dev.speed not in (2, 3):
                raise ValueError(f"Unexpected USB speed {dev.speed}")
            period = 125 * (1 << (ep.bInterval - 1)) if dev.speed == 3 else 1000 * ep.bInterval
            intervals[usb.util.endpoint_direction(ep.bEndpointAddress)] = period
    if set(intervals) != {usb.util.ENDPOINT_IN, usb.util.ENDPOINT_OUT}:
        raise ValueError("Missing interrupt endpoints")
    return companion.bInterfaceNumber, intervals


def config(dev, iface):
    body = bytes(dev.ctrl_transfer(READ, 1, 0xF7, iface, 31, timeout=800))
    if len(body) != 31 or body[0] != 5 or body[10] >= len(MODES):
        raise ValueError("Unsupported DS5Dongle configuration format")
    return body


def send(dev, iface, payload):
    if dev.ctrl_transfer(WRITE, 2, 0xF6, iface, payload, timeout=800) != len(payload):
        raise ValueError("Incomplete configuration write")


def switch(dev, iface, current, mode):
    path = dev.bus, dev.port_numbers
    if not path[1]:
        raise ValueError("Cannot identify the physical USB port")
    # Write only the prefix through polling_rate_mode.
    prefix = bytearray(current[:11])
    prefix[10] = mode
    send(dev, iface, b'\x01' + prefix)
    if config(dev, iface)[10] != mode:
        raise ValueError("Polling mode did not read back")
    send(dev, iface, b'\x03')
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        try:
            dev.ctrl_transfer(0x80, 0, 0, 0, 2, timeout=200)
        except usb.core.USBError as exc:
            if exc.errno == errno.ENODEV or exc.backend_error_code == -4:  # LIBUSB_ERROR_NO_DEVICE
                break
        time.sleep(0.02)
    else:
        raise ValueError("USB re-enumeration was not observed")
    usb.util.dispose_resources(dev)
    expected = (4000, 2000, 1000, 1000)[mode]
    while time.monotonic() < deadline:
        time.sleep(0.1)
        try:
            for new in bridges():
                if (new.bus, new.port_numbers) != path:
                    continue
                number, intervals = interfaces(new)
                if config(new, number)[10] == mode and set(intervals.values()) == {expected}:
                    return intervals
        except usb.core.USBError:
            continue
    raise ValueError("Could not verify configuration and both endpoints on the same USB port")


def describe(intervals):
    return f"USB interrupt interval: IN {intervals[usb.util.ENDPOINT_IN]} us, OUT {intervals[usb.util.ENDPOINT_OUT]} us"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", type=int, nargs="?", choices=range(4),
                        help="0=250 Hz, 1=500 Hz, 2=1000 Hz, 3=real-time")
    args = parser.parse_args()
    devices = list(bridges())
    if len(devices) != 1:
        raise ValueError(f"Expected one NanoApps gamepad, found {len(devices)}")
    dev = devices[0]
    iface, intervals = interfaces(dev)
    print(describe(intervals), flush=True)
    try:
        body = config(dev, iface)
    except usb.core.USBError as exc:
        raise ValueError(f"Configuration 0xF7 unavailable ({exc})") from exc
    print(f"Configured mode {body[10]} ({MODES[body[10]]})")
    if args.mode is not None:
        result = switch(dev, iface, body, args.mode)
        print(f"Verified mode {args.mode} ({MODES[args.mode]}). {describe(result)}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, usb.core.USBError) as exc:
        raise SystemExit(str(exc))
