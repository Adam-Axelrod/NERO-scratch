"""Zero the NERO gripper so position commands mean something.

A gripper reports `homing_status = False` until it has been told where its
closed position is. Until then the driver enables and reports width happily,
but every move_gripper_m() lands somewhere arbitrary - which looks exactly like
"the gripper is broken".

THE JAWS MOVE IN STEP 4. The arm itself is never enabled and never commanded,
so nothing swings; only the gripper opens and closes.

The procedure, from the SDK demo:
  1. disable the gripper, so the jaws go limp and can be moved by hand
  2. tell it the physical stroke it has (0.07 m or 0.1 m jaws)
  3. squeeze the jaws fully shut by hand, then zero there
  4. prove it by driving the jaws to a known width

Run: .venv\\Scripts\\python.exe gripper_calibrate.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

# Physical stroke of the jaws fitted to this arm. The SDK accepts 0.07 or 0.1
# only. Measure the jaws fully open if you are unsure - guessing here scales
# every later width command wrongly.
MAX_STROKE_M = 0.1

TEST_FORCE_N = 0.5      # gentle: this is a check, not a grip
SETTLE = 1.5

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)
robot.connect()


def status(gripper):
    """Fetch gripper feedback, or None."""
    return gripper.get_gripper_status()


def wait_zeroed(gripper, seconds=2.5):
    """Poll homing_status until it goes True, or `seconds` elapses."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        gs = status(gripper)
        if gs is not None and gs.msg.foc_status.homing_status:
            return True
        time.sleep(0.1)
    return False


def zero_with_retries(gripper, attempts=3):
    """Send the zero command and judge it by feedback, not by the ACK.

    calibrate_gripper() reports success only if a 0x476 response carrying
    instruction index 0x75 arrives within its timeout. That ACK does not always
    turn up, and its absence says nothing about whether the gripper zeroed -
    homing_status does. Judging by the ACK alone throws away a calibration the
    operator is still standing there holding the jaws for.

    Retries are safe: each one re-zeros at the same held position. Every command
    sent here leaves the gripper disabled, so the jaws never drive against the
    hand holding them shut.
    """
    for attempt in range(1, attempts + 1):
        acked = gripper.calibrate_gripper(timeout=2.0)
        if wait_zeroed(gripper):
            if not acked:
                print("    Zeroed (the gripper never sent an ACK, but "
                      "homing_status went True, which is what counts).")
            else:
                print("    Zeroed.")
            return True
        print(f"    attempt {attempt}/{attempts}: not zeroed yet"
              f"{'' if acked else ' (no ACK either)'}")
    return False


def die(message):
    """Stop with a message that lands before the disconnect line.

    SystemExit's own message is printed by the interpreter after the `finally`
    block has run, so passing text to it puts the reason *below* "Disconnected"
    and reads as if the failure came after the cleanup.
    """
    print(message)
    raise SystemExit(1)


def show(gripper, label):
    gs = status(gripper)
    if gs is None:
        print(f"   {label}: no feedback")
        return None
    f = gs.msg.foc_status
    print(f"   {label}: {gs.msg.value:+.4f} m  mode={gs.msg.mode}  "
          f"zeroed={f.homing_status}  enabled={f.driver_enable_status}  "
          f"error={f.driver_error_status}")
    return gs


try:
    # The arm only pushes feedback once a session has asserted follower mode,
    # and without feedback none of the checks below can tell success from
    # silence.
    robot.set_follower_mode()
    time.sleep(1.0)

    gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
    time.sleep(1.5)

    gs = show(gripper, "before")
    if gs is None:
        die("No gripper feedback (0x2A8). Nothing to calibrate - check the "
            "CAN + XT30 lead into the forearm port, then run gripper_check.py.")
    if gs.msg.foc_status.homing_status:
        print("\n   Already zeroed. Re-zeroing is harmless if the jaws have "
              "slipped;\n   Ctrl+C now to leave it alone.")

    # --- 1. let go -----------------------------------------------------
    print("\n[1] Disabling the gripper so the jaws go limp ...")
    gripper.disable_gripper()
    time.sleep(SETTLE)
    show(gripper, "limp")

    # --- 2. tell it how far it opens -----------------------------------
    print(f"\n[2] Setting the stroke to {MAX_STROKE_M} m ...")
    if gripper.set_gripper_teaching_pendant_param(
        teaching_range_per=100,
        max_range_config=MAX_STROKE_M,
        teaching_friction=1,
    ):
        print("    Accepted.")
    else:
        # Not fatal on its own - the value may already be correct, and the
        # readback below is the thing that actually matters.
        print("    No confirmation. Checking what it reports instead ...")

    param = gripper.get_gripper_teaching_pendant_param(timeout=2.0)
    if param is None:
        die("    Gripper will not report its stroke - stopping.")
    print(f"    Stroke now reads {param.msg.max_range_config:.3f} m")
    if abs(param.msg.max_range_config - MAX_STROKE_M) > 1e-6:
        die(f"    Wanted {MAX_STROKE_M} m. Zeroing against the wrong stroke "
            f"would scale every width command, so stopping here.")

    # --- 3. zero it ----------------------------------------------------
    print("\n[3] Squeeze the jaws FULLY CLOSED by hand and hold them there.")
    print("    This position becomes zero, so shut means shut - no gap.")
    input("    Holding them closed? Press Enter (Ctrl+C to abort): ")

    zeroed_now = zero_with_retries(gripper)
    time.sleep(SETTLE)
    show(gripper, "after zeroing")
    if not zeroed_now:
        # Not a failure yet. The documented order is disable -> zero -> enable,
        # and the driver is still disabled here, so homing_status has not
        # necessarily latched. Step 4 re-enables and asks again; that answer is
        # the one that counts.
        print("    homing_status still False while disabled - re-enabling in "
              "step 4 to settle it.")

    # --- 4. re-enable and prove it -------------------------------------
    print("\n[4] Re-enabling and checking the jaws track a commanded width.")
    print("    LET GO NOW. THE GRIPPER WILL MOVE - keep fingers clear.")
    input("    Hands clear? Press Enter (Ctrl+C to skip): ")

    half = round(MAX_STROKE_M / 2, 4)
    results = []
    for target in (half, 0.0, half):
        # move_gripper_m() carries the enable bit, so this is also what brings
        # the driver back out of the disabled state step 1 put it in.
        gripper.move_gripper_m(target, force=TEST_FORCE_N)
        time.sleep(SETTLE)
        gs = status(gripper)
        if gs is None:
            print(f"    -> {target:.4f} m: no feedback")
            results.append(False)
            continue
        error = abs(gs.msg.value - target)
        ok = error < 0.005
        results.append(ok)
        print(f"    -> commanded {target:.4f} m, reads {gs.msg.value:+.4f} m "
              f"({'ok' if ok else f'OFF BY {error * 1000:.0f} mm'})")

    gs = show(gripper, "final")
    zeroed_final = gs is not None and gs.msg.foc_status.homing_status

    print()
    if zeroed_final and all(results):
        print("Done - zeroed and tracking. shake.py will grip.")
    elif all(results):
        # Tracking is the property that actually matters; the flag is only a
        # proxy for it. Say which one is unhappy rather than declaring victory.
        print("Jaws track their targets, but homing_status still reads False.")
        print("Usable, but shake.py checks that flag and will refuse to grip.")
        print("Zero it from the web UI or pendant to set the flag properly.")
    else:
        print("The jaws are NOT tracking commanded widths.")
        print("Zero it from the web UI or pendant, then re-run gripper_check.py.")

except KeyboardInterrupt:
    print("\nAborted.")

finally:
    # The arm's motors were never enabled here, so there is nothing holding to
    # take away. The gripper is left however this script last set it.
    robot.disconnect()
    print("Disconnected.")
