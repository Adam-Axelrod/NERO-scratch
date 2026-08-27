"""Active CAN probe for the NERO arm.

Unlike check_can.py (which only listens), this SENDS a firmware request and
waits for the reply. An arm that is not pushing feedback still answers a
direct request, so this distinguishes "silent arm" from "broken link".

Still does NOT enable the motors - nothing moves.

Run: .venv\\Scripts\\python.exe probe_arm.py
"""

import can
from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

CHANNEL = "0"
BITRATE = 1_000_000

# --- Step 1: can we transmit at all? -----------------------------------
print("[1] Raw transmit test ...")
bus = can.Bus(interface="agx_cando", channel=CHANNEL, bitrate=BITRATE)
try:
    bus.send(can.Message(arbitration_id=0x151,
                         data=bytes(8),
                         is_extended_id=False), timeout=1.0)
    print("    TX accepted by adapter.")
except can.CanOperationError as e:
    print("    TX FAILED:", e)
    print("    A failing transmit points at the bus itself: no termination,")
    print("    no powered node listening, or a broken H/L pair.")
finally:
    bus.shutdown()

# --- Step 2: ask the arm for its firmware ------------------------------
print("\n[2] Firmware request via SDK ...")
cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.DEFAULT,
    interface="agx_cando",
    channel=CHANNEL,
)
robot = AgxArmFactory.create_arm(cfg)
robot.connect()

try:
    fw = robot.get_firmware(timeout=5.0)
    if fw is None:
        print("    No reply in 5 s.")
        print("    Arm is powered (green light)? Is 120 ohm termination present?")
    else:
        print("    ARM REPLIED. software_version =", fw["software_version"])
        sv = fw["software_version"]
        pick = ("V120" if sv >= "1.20" else
                "V112" if sv >= "1.12" else
                "V111" if sv >= "1.11" else "DEFAULT (CAN push must be enabled in web UI)")
        print("    Use NeroFW." + pick, "in connect.py")
finally:
    robot.disconnect()
