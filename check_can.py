"""Passive CAN link check for the NERO arm.

Does NOT enable the motors — it only opens the bus and listens, so it is safe
to run with the arm powered and within reach of things.

Run: .venv\\Scripts\\python.exe check_can.py
"""

import can

CHANNEL = "0"
BITRATE = 1_000_000
LISTEN_SECONDS = 3.0

print("Opening agx_cando channel", CHANNEL, "at", BITRATE, "bit/s ...")

try:
    bus = can.Bus(interface="agx_cando", channel=CHANNEL, bitrate=BITRATE)
except can.CanInitializationError as e:
    print("\nFAILED to open the adapter:", e)
    print("\n'detected 0 device(s)' means Windows does not see the CAN adapter.")
    print("Check the USB-C cable and that the adapter appears in Device Manager.")
    raise SystemExit(1)

print("Adapter opened OK.\n")

try:
    ids = {}
    for _ in range(2000):
        msg = bus.recv(timeout=LISTEN_SECONDS)
        if msg is None:
            break
        ids[msg.arbitration_id] = ids.get(msg.arbitration_id, 0) + 1

    if not ids:
        print("Adapter works, but NO CAN traffic arrived in", LISTEN_SECONDS, "s.")
        print("Usually means: arm not powered, H/L swapped, or CAN feedback off")
        print("on firmware <= 1.11.")
        raise SystemExit(2)

    total = sum(ids.values())
    print(f"Link is UP - {total} frames from {len(ids)} CAN IDs:")
    for arb_id in sorted(ids):
        print(f"  0x{arb_id:03X}  x{ids[arb_id]}")
finally:
    bus.shutdown()
