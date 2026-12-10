"""Temporarily select local BR/EDR channel assessment for a NanoOS benchmark."""

import time
from contextlib import contextmanager
from struct import Struct, pack

WIRE = Struct("<4sIBBBB")
QUERY = 2
IDLE, WRITE_QUEUED, WRITE_SENT, READ_QUEUED, READ_SENT, DONE, ERROR = range(7)
TERMINAL = (IDLE, DONE, ERROR)


def snapshot(dev, iface):
    try:
        data = dev.ctrl_transfer(0xC1, 0x54, 0, iface, WIRE.size, timeout=800)
    except OSError as exc:
        if getattr(exc, "backend_error_code", None) == -9:
            raise ValueError(
                "This firmware does not expose NanoOS AFH control"
            ) from exc
        raise
    if len(data) != WIRE.size:
        raise ValueError("Short NanoOS AFH status")
    magic, generation, request, phase, mode, error = WIRE.unpack(data)
    if magic != b"AFH1" or request > QUERY or phase > ERROR or mode not in (0, 1, 255):
        raise ValueError("Invalid NanoOS AFH status")
    return generation, request, phase, mode, error


def issue(dev, iface, action, generation):
    size = dev.ctrl_transfer(
        0x41, 0x54, action, iface, pack("<I", generation), timeout=800
    )
    if size != 4:
        raise ValueError("Incomplete AFH request")


def wait(dev, iface, generation, action):
    deadline = time.monotonic() + 3
    while True:
        gen, request, phase, mode, error = snapshot(dev, iface)
        if (gen, request) != (generation, action):
            raise ValueError("AFH transaction changed during the measurement")
        if phase == ERROR:
            raise ValueError(
                f"Controller rejected AFH transaction (status 0x{error:02x})"
            )
        if phase == DONE:
            if mode == 255 or (action != QUERY and mode != action):
                raise ValueError("Controller AFH read-back differs from requested mode")
            return mode
        if time.monotonic() >= deadline:
            raise ValueError("Timed out waiting for controller AFH completion")
        time.sleep(0.02)


@contextmanager
def selected(dev, iface, target):
    generation, _, phase, _, _ = snapshot(dev, iface)
    if phase not in TERMINAL:
        raise ValueError("Another AFH transaction is pending")
    issue(dev, iface, QUERY, generation)
    generation = (generation + 1) & 0xFFFFFFFF
    original = wait(dev, iface, generation, QUERY)
    changed = target != original
    measurement = {"before": original, "during": target}
    expected = (generation + int(changed)) & 0xFFFFFFFF
    verifying = False
    try:
        if changed:
            issue(dev, iface, target, generation)
            wait(dev, iface, expected, target)
        yield measurement
        # No other client or controller reset may invalidate this window.
        verifying = True
        issue(dev, iface, QUERY, expected)
        measurement["after_capture"] = wait(
            dev, iface, (expected + 1) & 0xFFFFFFFF, QUERY
        )
        if measurement["after_capture"] != target:
            raise ValueError("Controller AFH mode changed during the measurement")
    finally:
        if changed:
            gen, action, _, _, _ = snapshot(dev, iface)
            probing = (
                verifying and gen == (expected + 1) & 0xFFFFFFFF and action == QUERY
            )
            if gen == generation:
                # SET never reached DATA on USB; no controller state changed.
                pass
            elif not probing and (gen != expected or action != target):
                raise ValueError(
                    "AFH state changed externally; restoration ownership lost"
                )
            else:
                # Device queues restoration behind any in-flight controller command.
                issue(dev, iface, 3 + original, gen)
                wait(dev, iface, (gen + 1) & 0xFFFFFFFF, original)
        measurement["restored"] = original
