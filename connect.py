"""Minimal connect / enable / move example for the NERO arm.

THIS MOVES THE ARM. Run check_can.py, probe_arm.py and enable_feedback.py
first to confirm the link is healthy.

Run: .venv\\Scripts\\python.exe connect.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

# 1. Configure the connection (Windows uses 'agx_cando', channel '0')
cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,  # arm reports software_version 1.20
    interface="agx_cando",
    channel="0"
)

# 2. Initialize the arm
robot = AgxArmFactory.create_arm(cfg)

# 3. Connect and enable the motors.
#    enable() returns a bool and can report False on the first calls, so retry
#    until every joint is actually enabled - otherwise the move below is sent
#    to motors that are still off.
robot.connect()

deadline = time.monotonic() + 5.0
while not robot.enable():
    if time.monotonic() > deadline:
        robot.disconnect()
        raise SystemExit("Motors did not enable within 5 s.")
    time.sleep(0.01)

print("NERO Arm is connected and ready to move!")

# Keep the first commanded motion slow.
robot.set_speed_percent(20)

# Example: Move to a specific joint configuration (radians)
#robot.move_j([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
