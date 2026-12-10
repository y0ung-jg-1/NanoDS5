"""Read a NanoOS diagnostic image's HCI trace ring and its reconnect accept role.

usage: hci_trace.py            print the last 128 HCI commands, events and L2CAP signalling
       hci_trace.py role [central|peripheral]   read or select the role for the next reconnect

Needs an N31_INPUT_STATS=1 image in DualSense mode, PyUSB and libusb. Times are
seconds before the read, on the bridge's millisecond clock.
"""
import struct
import sys

import usb.core
from poll_mode import READ, interfaces

EVENTS = {0x01: "InquiryComplete", 0x03: "ConnComplete", 0x04: "ConnRequest", 0x05: "DisconnComplete",
          0x06: "AuthComplete", 0x07: "RemoteName", 0x08: "EncryptChange", 0x0b: "RemoteFeatures",
          0x0c: "RemoteVersion", 0x0e: "CmdComplete", 0x0f: "CmdStatus", 0x10: "HardwareError",
          0x12: "RoleChange", 0x14: "ModeChange", 0x17: "LinkKeyRequest", 0x18: "LinkKeyNotify",
          0x1b: "MaxSlots", 0x1d: "ConnPktType", 0x1e: "QoSViolation", 0x20: "PageScanRepMode",
          0x23: "RemoteExtFeatures", 0x30: "EncKeyRefresh", 0x31: "IOCapRequest", 0x32: "IOCapResponse",
          0x33: "UserConfirm", 0x36: "SSPComplete", 0x38: "LSTOChanged", 0x3d: "RemoteHostFeatures",
          0xff: "Vendor"}
SIG = {1: "CmdReject", 2: "ConnReq", 3: "ConnRsp", 4: "ConfReq", 5: "ConfRsp", 6: "DiscReq", 7: "DiscRsp",
       8: "EchoReq", 9: "EchoRsp", 10: "InfoReq", 11: "InfoRsp"}
STEPS = "OFF RESET PATCH VER SSP INQ CONNECT AUTH CTRL INTR HID ERR READY".split()


def find():
    for d in usb.core.find(find_all=True):
        try:
            if d.manufacturer == "NanoApps":
                return d
        except Exception:
            pass
    sys.exit("no NanoOS bridge in DualSense mode")


def role(dev, value):
    iface, _ = interfaces(dev)
    return dev.ctrl_transfer(READ, 0x55, value, iface, 1, timeout=800)[0]


def dump(dev):
    iface, _ = interfaces(dev)
    data = bytes(dev.ctrl_transfer(READ, 0x53, 2, iface, 16 + 16 * 128, timeout=1500))
    magic, count, now, accept = struct.unpack_from("<4sIIB", data)
    assert magic == b"TRC1", magic
    n = min(count, 128)
    print(f"entries {count} (showing {n}), accept_role={'central' if accept == 0 else 'peripheral'}, now={now} ms")
    for k in range(count - n, count):
        ms, kind, code, value, raw = struct.unpack_from("<IBBH8s", data, 16 + 16 * (k % 128))
        t = (ms - now) / 1000
        if kind == 1:
            text = f"EVT {EVENTS.get(code, hex(code))}({code:#04x}) len={value} {raw[:min(value, 8)].hex(' ')}"
        elif kind == 2:
            text = f"CMD {value:#06x} len={code} {raw[:min(code, 8)].hex(' ')}"
        elif kind in (3, 4):
            text = (f"SIG {'<-' if kind == 3 else '->'} {SIG.get(code, hex(code))} id={value >> 8} "
                    f"len={value & 255} {raw[:min(value & 255, 8)].hex(' ')}")
        elif kind == 5:
            text = f"STEP {STEPS[code] if code < len(STEPS) else code} phase={value}"
        elif kind == 6:
            text = f"ACL idle {value} ms before disconnect"
        elif kind == 7:
            text = f"SDP <- pdu={code:#04x} len={value} {raw[:min(value - 5, 8)].hex(' ')}"
        else:
            text = f"? kind={kind}"
        print(f"{t:9.3f}s  {text}")


dev = find()
if len(sys.argv) > 1 and sys.argv[1] == "role":
    want = sys.argv[2] if len(sys.argv) > 2 else None
    value = {None: 0, "central": 0x100, "peripheral": 0x101}[want]
    r = role(dev, value)
    print("accept role:", "central" if r == 0 else "peripheral")
else:
    dump(dev)
