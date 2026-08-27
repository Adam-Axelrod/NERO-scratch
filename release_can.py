"""Close the CAN session and hand the arm over to the web UI.

The web UI and a live `pyAgxArm` session both assert a control mode, so they
fight over the arm if they are up at the same time - the UI answers "Please
configure the correct control mode" and commands go nowhere. This releases the
Python side cleanly before you click WEB.

What it does, in order:

  1. Opens a session. This is the only way to get a handle to close.
  2. Reports what state the arm is in.
  3. Asserts follower mode. Leader mode leaves CAN active reporting OFF, and an
     arm handed to the web UI in that state looks dead to it for the same
     reason it looks dead to `check_can.py`. Follower is the power-up default,
     so this is where the web UI expects to find it.
  4. Disconnects, which stops the read thread and frees the CAN adapter.

THE ARM DOES NOT MOVE. The motors are never enabled here, and - importantly -
never disabled either: the NERO has no holding brakes, so `disable()` would
drop it. Whatever is holding the arm up stays holding it. See `recover.py`.

This cannot close a session belonging to a *different* process. The USB-CAN
adapter is claimed per process, so if `backdrive.py` or `shake.py` is still
running in another terminal, stop that process - this script will only report
that the adapter is busy.

Run: .venv\\Scripts\\python.exe release_can.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

SETTLE = 1.0

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)

print("[1] Opening a session so there is something to close ...")
try:
    robot.connect()
except Exception as exc:                          # noqa: BLE001 - diagnostic
    print(f"    Could not open the bus: {exc}\n")
    print("    Something else already holds the CAN adapter - most likely a")
    print("    script still running in another terminal. Stop that process")
    print("    (Ctrl+C, or close the terminal) and the adapter frees itself;")
    print("    nothing here can release it on that process's behalf.")
    print("    Either way the Python side is not holding the arm, so the web")
    print("    UI is clear once that process is gone.")
    raise SystemExit(1)

try:
    print("[2] Reading the arm's state before letting go ...")

    # Every getter can return None, and in leader mode they go stale rather
    # than absent - so this is a report, not a gate. Nothing below depends on
    # it succeeding.
    angles = robot.get_joint_angles()
    if angles is None:
        print("    No joint feedback. Either the arm is in leader mode with")
        print("    CAN push off, or it is not powered. Handing over anyway -")
        print("    step 3 is the fix for the first case.")
    else:
        print("    Pose (deg):", "  ".join(
            f"j{i}{a * 57.29577951308232:+8.2f}"
            for i, a in enumerate(angles.msg, start=1)
        ))

    status = robot.get_arm_status()
    if status is not None:
        ctrl_mode = getattr(status.msg, "ctrl_mode", None)
        if ctrl_mode is not None:
            print(f"    ctrl_mode = {ctrl_mode}")

    # 3. Follower mode is what the web UI expects to find and what the arm
    #    powers up in. Sending it needs no reply, so it works even while the
    #    arm is silent in leader mode.
    print("\n[3] Asserting follower mode ...")
    robot.set_follower_mode()
    time.sleep(SETTLE)

    if robot.get_joint_angles() is not None:
        print("    Feedback is streaming - the arm is in follower mode.")
    else:
        print("    Still no feedback. If the web UI cannot see the arm either,")
        print("    run recover.py once this script has let go.")

except KeyboardInterrupt:
    print("\nAborted - disconnecting anyway.")

finally:
    # Deliberately no disable(): with no holding brakes, disabling the motors
    # lets the arm fall under its own weight. The gripper is left alone too -
    # it may be holding something.
    print("\n[4] Disconnecting ...")
    robot.disconnect()
    print("    CAN session closed, adapter free.")
    print()
    print("The web UI is clear to take over:")
    print("  WiFi agx-7ax-xx / 12345678  ->  http://192.168.31.1/")
    print("  or ethernet, controller at 10.90.0.150")
    print("  login admin / 123456, then click WEB at the top to take control.")
