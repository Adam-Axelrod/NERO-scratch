"""Diagnose a NERO gripper that is not moving or not reporting.

Never enables the arm motors and never commands a joint. The optional jaw test
at the end moves the gripper only, and is off by default.

The gripper takes commands on 0x159. It does NOT own 0x2A8: that ID keeps
arriving with the gripper physically unplugged, because it belongs to the arm
controller's feedback block alongside the joints (0x2A5/0x2A6/0x2A7, and 0x2A9
for j7). So a 0x2A8 reading is the controller's idea of the gripper, not the
gripper's own report, and its presence proves nothing about what is fitted.

Every "the gripper does nothing" symptom is one of a small number of things:

  no 0x2A8 at all                  ->  the arm is not reporting at all, which
                                       is an arm problem, not a gripper one:
                                       probe_arm.py, then recover.py
  homing_status False              ->  never zeroed; position commands have no
                                       reference to work from (gripper_calibrate.py)
  max_range_config 0.000           ->  no stroke configured, so width commands
                                       in metres mean nothing
  mode "angle"                     ->  move_gripper_m() is a width command
  all of the above fine, jaws
    still do not move              ->  check driver_error_status / overcurrent

DO NOT diagnose this by listening to the bus with a passive can.Bus. The arm
only pushes feedback while an SDK session has asserted follower mode, so a
standalone listener run after the session ends reports a completely silent bus
even when everything is healthy - it says "arm not reporting" when the truth is
"nobody asked it to". Everything below therefore runs inside one live session.

Run: .venv\\Scripts\\python.exe gripper_check.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

# Command the jaws after reporting. This MOVES THE GRIPPER - keep fingers out
# of it. The arm itself stays where it is; the motors are never enabled.
MOVE_JAWS = False
TEST_OPEN_M = 0.060
TEST_CLOSE_M = 0.040
TEST_FORCE_N = 0.5      # low: this is a probe, not a grip
SETTLE = 1.5


def describe_status(gs):
    """Print the decoded gripper feedback and what each flag means here."""
    f = gs.msg.foc_status
    unit = "deg" if gs.msg.mode == "angle" else "m"
    print(f"   mode           : {gs.msg.mode}  (value is in {unit})")
    print(f"   value          : {gs.msg.value:+.4f} {unit}")
    print(f"   force          : {gs.msg.force:+.3f} N")
    print(f"   feedback rate  : {gs.hz:.1f} Hz")
    print(f"   zeroed         : {f.homing_status}")
    print(f"   driver enabled : {f.driver_enable_status}")
    print(f"   driver error   : {f.driver_error_status}")
    print(f"   overcurrent    : {f.driver_overcurrent}")
    print(f"   driver hot     : {f.driver_overheating}")
    print(f"   motor hot      : {f.motor_overheating}")
    print(f"   voltage low    : {f.voltage_too_low}")
    print(f"   sensor fault   : {f.sensor_status}")

    problems = []
    if not f.homing_status:
        problems.append(
            "NOT ZEROED. Position commands have no reference, so the jaws "
            "will not go where you ask. Run gripper_calibrate.py."
        )
    if f.driver_error_status:
        problems.append(
            "Driver is in error. reset_gripper() clears it; if it comes "
            "straight back, the jaws are jammed or the supply is sagging."
        )
    if f.voltage_too_low:
        problems.append("Supply voltage low - the driver will refuse to move.")
    if f.driver_overcurrent:
        problems.append("Overcurrent - something is obstructing the jaws.")
    if gs.msg.mode == "angle":
        problems.append(
            "In ANGLE mode, but shake.py uses move_gripper_m(), a width "
            "command. Either call move_gripper_deg() or let move_gripper_m() "
            "switch it to width mode (it sends the width enable code)."
        )
    return problems


def main():
    print("1. Connecting (motors are never enabled, nothing moves) ...")
    cfg = create_agx_arm_config(
        robot=ArmModel.NERO,
        firmeware_version=NeroFW.V120,
        interface="agx_cando",
        channel="0",
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()

    try:
        # Asserting follower mode is what makes the arm push feedback at all.
        # Without it every read below comes back None on a perfectly healthy
        # arm.
        robot.set_follower_mode()
        time.sleep(1.0)

        if robot.get_joint_angles() is None:
            print("   No joint feedback even after set_follower_mode().")
            print("   Fix the arm first: probe_arm.py, then recover.py.")
            return
        print("   Arm is pushing feedback.")

        print("\n2. Reading the gripper ...")
        gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
        # init_effector() only attaches a driver - it succeeds whether or not
        # any gripper exists, so it proves nothing on its own. Give the read
        # thread a moment to catch a frame.
        time.sleep(1.5)

        gs = gripper.get_gripper_status()
        if gs is None:
            print("   No 0x2A8 decoded. That is the controller not reporting,")
            print("   not the gripper: probe_arm.py, then recover.py.")
            return

        # Not "the gripper is reporting" - 0x2A8 comes from the controller and
        # arrives with nothing plugged in. The flags below are what it believes
        # about the gripper, which is only worth as much as the connection is.
        print("   Controller is reporting a gripper:\n")
        problems = describe_status(gs)

        param = gripper.get_gripper_teaching_pendant_param(timeout=2.0)
        if param is None:
            print("\n   Teaching pendant params: no reply.")
        else:
            print(f"\n   max stroke     : {param.msg.max_range_config:.3f} m")
            print(f"   teaching range : {param.msg.teaching_range_per} %")
            print(f"   friction       : {param.msg.teaching_friction}")
            if not param.msg.max_range_config:
                problems.append(
                    "Max stroke reads 0 m - no stroke is configured, so a "
                    "width command in metres has nothing to scale against. "
                    "Set it to 0.07 (or 0.1 for the long-stroke jaws) with "
                    "set_gripper_teaching_pendant_param(max_range_config=0.07)."
                )

        if problems:
            print("\n   FINDINGS:")
            for n, p in enumerate(problems, start=1):
                print(f"     {n}. {p}")
        else:
            print("\n   Nothing wrong in the status flags.")

        if not MOVE_JAWS:
            print("\n3. Jaw test skipped (MOVE_JAWS is False).")
            return

        print("\n3. Jaw test - THE GRIPPER WILL MOVE. Keep fingers clear.")
        input("   Press Enter to continue, Ctrl+C to skip: ")
        for target in (TEST_OPEN_M, TEST_CLOSE_M, TEST_OPEN_M):
            before = gripper.get_gripper_status()
            before_v = before.msg.value if before else None
            gripper.move_gripper_m(target, force=TEST_FORCE_N)
            time.sleep(SETTLE)
            after = gripper.get_gripper_status()
            after_v = after.msg.value if after else None
            moved = (
                before_v is not None
                and after_v is not None
                and abs(after_v - before_v) > 1e-4
            )
            print(f"   -> {target * 1000:.0f} mm: "
                  f"{before_v:.4f} -> {after_v:.4f} m  "
                  f"{'moved' if moved else 'NO MOVEMENT'}")

    except KeyboardInterrupt:
        print("\n   Skipped.")
    finally:
        # Motors were never enabled, so there is nothing to leave holding.
        robot.disconnect()
        print("\nDisconnected.")


main()
