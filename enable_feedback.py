"""Check the NERO's active CAN feedback reporting.

On firmware >= 1.12 there is nothing to turn on: the arm powers up in follower
mode with CAN push already enabled, and the old `set_normal_mode()` call is a
compatibility no-op. So this now just confirms feedback is streaming, and puts
the arm back into follower mode if it was left in leader (drag) mode.

Does NOT enable the motors - nothing moves.

Run: .venv\\Scripts\\python.exe enable_feedback.py
"""

import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)
robot.connect()

try:
    fw = robot.get_firmware(timeout=5.0)
    if fw is None:
        raise SystemExit("No reply from arm - is it powered? Run probe_arm.py first.")
    print("Connected. firmware:", fw["software_version"])

    print("Setting follower mode (the power-up default on >= 1.12) ...")
    robot.set_follower_mode()
    time.sleep(1.0)

    # Did feedback actually start? Joint state should now update on its own.
    print("\nSampling joint feedback for 3 s ...")
    seen = 0
    for _ in range(30):
        if robot.get_joint_angles() is not None:
            seen += 1
        time.sleep(0.1)

    if seen:
        print(f"Feedback is streaming ({seen}/30 samples had joint state).")
        print("You are ready to run connect.py.")
    else:
        print("Still no joint feedback. If the arm was last used for drag")
        print("teaching it may be stuck in leader mode - run recover.py.")
finally:
    robot.disconnect()
