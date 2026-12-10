"""Prepare local board firmware and optional test peer for a private build."""
from hashlib import sha256
from pathlib import Path
import os
import re
import sys

out = Path(sys.argv[1])
firmware = os.environ.get("N31_BCM_HCD")
data = Path(firmware).read_bytes() if firmware else b""
if firmware and sha256(data).hexdigest() != "990abf052758c62977a04025fb0bf186ee7507aa505414fbb00c2536f9b26a38":
    sys.exit("Unrecognized BCM2076B1 HCD; use the file from the N31 iOS image")
peer_path = os.environ.get("N31_DS5_PEER_FILE")
peer = bytes(6)
if peer_path:
    address = Path(peer_path).read_text().strip().replace("-", ":")
    if not re.fullmatch(r"(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}", address):
        sys.exit("Invalid Bluetooth peer address")
    peer = bytes.fromhex(address.replace(":", ""))
    if peer in (bytes(6), bytes([255]) * 6):
        sys.exit("Invalid Bluetooth peer address")
out.joinpath("local_config.h").write_text(
    "static const uint8_t preferred_peer[6] = {" + ",".join(map(str, peer)) + "};\n"
    # NanoOS passes BT_PAD_ADDR directly to HCI, which uses wire order.
    + "#define BT_PAD_ADDR {" + ",".join(map(str, reversed(peer))) + "}\n"
)
out.joinpath("bcm_image.c").write_text(
    "#include <stdint.h>\nconst int brcm_patch_ram_length=" + str(len(data))
    + ";\nconst char brcm_patch_version[]=\"BCM2076B1\";\nconst uint8_t brcm_patchram_buf[]={"
    + (",".join(map(str, data)) if data else "0") + "};\n"
)
