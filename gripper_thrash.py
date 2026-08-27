"""Test whether a powered NERO gripper thrashes when its jaws are back-driven.

The runaway in backdrive.py was reproduced by holding the arm in drag mode and
pulling the jaws open by hand against a powered gripper. Power alone did not do
it (19 s, undisturbed, nothing) and limp jaws never did it (50 s, nothing). The
disturbance is what was missing.

That points at an ordinary servo fighting back rather than anything to do with
leader mode, so this run takes leader mode away and changes nothing else. If
the jaws still thrash here, the 0x159 teaching broadcast has nothing to do with
it and backdrive.py needs no gripper guard - it needs the jaws left limp, or
left alone.

Three phases, in follower mode throughout, the powered ones holding the jaws
MID-TRAVEL where they are free to overshoot in either direction:

  [1] limp, disturbed      the control. Nothing to servo, so nothing to fight.
  [2] powered, undisturbed the other control. Reproduces the 19 s null.
  [3] powered, disturbed   the test. This is the condition that thrashed.

The first run of this script came back quiet in phase 3 and did not mean it:
it held the jaws wherever they already were, which was +0.0000 m on the closed
stop, where the stop absorbs the error and the servo cannot overshoot. The
drag-mode reproduction had been holding at 0.0231 m, mid-travel. See HOLD_AT_M.

RESULT, firmware 1.20, after that was fixed: NO THRASH. Held mid-travel and
back-driven both ways, the jaws spring back to the commanded position and
settle. The gripper's own servo is stable under disturbance.

So the instability needs leader mode, and the mechanism that fits every result
is the loop through the controller: in leader mode it republishes the gripper's
measured position on 0x159, the gripper's own command ID, so a disturbance
comes back as a command to chase. In follower mode - this script - the gripper
holds one fixed command and there is no loop, which is why it settles here.

THE ARM'S MOTORS ARE NEVER ENABLED and leader mode is never entered, so the arm
does not move and cannot fall. Only the gripper is live.

Back-drive the jaws with a rigid object - the shaft of a screwdriver, a wooden
dowel - rather than your fingers. It is only 0.5 N, but a jaw that is
oscillating is a jaw that closes as well as opens, and it does so faster than
you will let go. Stop at any time with Ctrl+C.

Follower mode keeps active CAN reporting ON, so unlike the drag-mode runs this
gets 0x2A8 live: the gripper's own measured position AND its status flags,
which is how driver_error_status and driver_overcurrent below can be believed.

Run: .venv\\Scripts\\python.exe gripper_thrash.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

HOLD_FORCE_N = 0.5      # what the gripper is asked to hold with. Keep it low.
SAMPLE_HZ = 20.0
SECONDS = 20.0          # per phase, or until Ctrl+C

# Where the jaws are asked to hold during phases 2 and 3. This has to be
# MID-TRAVEL, and the first version of this script got it wrong: it held
# "wherever the jaws already are", which after a zeroing run was +0.0000 m,
# hard against the closed stop. A servo on its stop cannot overshoot - the stop
# takes the error on one side - so it settles, and phase 3 came back quiet
# while the drag-mode reproduction had been holding at 0.0231 m with the jaws
# free to move either way. Same servo, different problem.
#
# Stroke on this gripper reads 0.100 m, so 0.030 is clear of both ends.
HOLD_AT_M = 0.030

# Movement smaller than this is dither on a stationary reading, not motion. One
# raw count is 1e-6 m, so this is 200 counts.
DEADBAND_M = 0.0002

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)


def reversals(values, deadband=DEADBAND_M):
    """Count direction changes, ignoring movement smaller than `deadband`.

    An oscillation is what this is looking for, and amplitude alone does not
    identify one: being pushed open and held there is a single large step with
    no reversals, while thrashing turns round again and again. The deadband is
    what stops sensor dither being counted as thousands of tiny reversals.
    """
    count = 0
    direction = 0
    anchor = values[0]
    for value in values[1:]:
        if abs(value - anchor) < deadband:
            continue
        moving = 1 if value > anchor else -1
        if direction and moving != direction:
            count += 1
        direction = moving
        anchor = value
    return count


def sample(gripper, seconds, label):
    """Collect (t, value) from 0x2A8 with a live readout. Ctrl+C stops early."""
    rows = []
    flags = {"error": False, "overcurrent": False, "enabled": None}
    period = 1.0 / SAMPLE_HZ
    start = time.monotonic()
    try:
        while time.monotonic() - start < seconds:
            gs = gripper.get_gripper_status()
            now = time.monotonic() - start
            if gs is not None:
                rows.append((now, gs.msg.value))
                f = gs.msg.foc_status
                # Latched, not sampled: a fault that appears for one frame in
                # the middle of a thrash is the interesting one, and printing
                # only the final state would miss it.
                flags["error"] |= f.driver_error_status
                flags["overcurrent"] |= f.driver_overcurrent
                flags["enabled"] = f.driver_enable_status
                values = [v for _, v in rows]
                swing = (max(values) - min(values)) * 1000
                print(f"   {now:5.1f}s  {gs.msg.value:+.4f} m  "
                      f"swing {swing:6.2f} mm  "
                      f"reversals {reversals(values):3d}".ljust(70), end="\r")
            time.sleep(period)
    except KeyboardInterrupt:
        print()
        print("   stopped by Ctrl+C.")
    print()
    return rows, flags


def report(rows, flags, label):
    """Print what a phase measured and whether it counts as thrashing."""
    print(f"\n--- {label} ---")
    if len(rows) < 2:
        print("   no samples - 0x2A8 is not reporting.")
        return None

    values = [v for _, v in rows]
    swing = (max(values) - min(values)) * 1000
    turns = reversals(values)
    print(f"   samples     : {len(rows)} over {rows[-1][0]:.0f} s")
    print(f"   range       : {min(values):+.4f} .. {max(values):+.4f} m")
    print(f"   swing       : {swing:.2f} mm")
    print(f"   reversals   : {turns}")
    print(f"   driver enable at end: {flags['enabled']}")
    if flags["error"]:
        print("   DRIVER ERROR was set at some point during this phase.")
    if flags["overcurrent"]:
        print("   OVERCURRENT was set at some point during this phase.")

    # Both conditions, because either alone is something else: a big swing with
    # no reversals is the jaws being pushed somewhere and held, and reversals
    # inside the deadband are noise that the deadband has already excluded.
    thrashing = swing > 1.0 and turns >= 4
    print(f"   verdict     : {'THRASHING' if thrashing else 'not thrashing'}")
    return thrashing


robot.connect()

try:
    # Follower mode is what makes the arm push feedback. It is also the mode
    # this whole run stays in - that is the point of the experiment.
    robot.set_follower_mode()
    time.sleep(1.0)

    gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
    time.sleep(1.5)

    gs = gripper.get_gripper_status()
    if gs is None:
        raise SystemExit("No 0x2A8 - the arm is not reporting. Run recover.py.")
    if gs.msg.mode == "angle":
        raise SystemExit(
            "Gripper is in ANGLE mode; this script assumes width mode "
            "(metres) throughout. Put it back into width mode first."
        )
    print(f"Gripper reads {gs.msg.value:+.4f} m, "
          f"enabled={gs.msg.foc_status.driver_enable_status}, "
          f"zeroed={gs.msg.foc_status.homing_status}")
    print("The arm's motors are NOT enabled and drag mode is NOT used.")

    print("\n[1] LIMP, disturbed. The jaws go limp; open and close them by hand.")
    gripper.disable_gripper()
    time.sleep(1.0)
    input("    Ready? Press Enter, then work the jaws (Ctrl+C to move on): ")
    limp_rows, limp_flags = sample(gripper, SECONDS, "limp")

    print(f"\n[2] POWERED at {HOLD_AT_M:+.4f} m, undisturbed. "
          f"DO NOT TOUCH THE JAWS.")
    print("    THE JAWS WILL MOVE THERE NOW - keep clear.")
    input("    Hands off? Press Enter (Ctrl+C to move on): ")
    gripper.move_gripper_m(HOLD_AT_M, force=HOLD_FORCE_N)
    time.sleep(2.0)

    # Confirm it actually arrived. Holding mid-travel is the whole point of
    # these two phases, and a gripper that never left the stop would repeat the
    # earlier false negative without saying so.
    gs = gripper.get_gripper_status()
    if gs is None or abs(gs.msg.value - HOLD_AT_M) > 0.005:
        reads = "no feedback" if gs is None else f"{gs.msg.value:+.4f} m"
        print(f"    WARNING: asked for {HOLD_AT_M:+.4f} m but reads {reads}.")
        print("    The jaws are not mid-travel, so phase 3 will not test what")
        print("    it is meant to. Check the stroke config in gripper_check.py.")
    else:
        print(f"    Holding at {gs.msg.value:+.4f} m, clear of both stops.")
    still_rows, still_flags = sample(gripper, SECONDS, "powered, still")

    print("\n[3] POWERED, disturbed. THIS IS THE TEST - the jaws may run away.")
    print("    Pull them open against the servo with a rigid object, not your")
    print("    fingers, and be ready to let go. Ctrl+C stops it.")
    print("    Work them BOTH WAYS and let go partway - the jaws are free to")
    print("    overshoot in either direction here, which they were not when")
    print("    this held them on the closed stop.")
    input("    Ready? Press Enter: ")
    gripper.move_gripper_m(HOLD_AT_M, force=HOLD_FORCE_N)
    time.sleep(1.0)
    push_rows, push_flags = sample(gripper, SECONDS, "powered, disturbed")

    limp = report(limp_rows, limp_flags, "[1] LIMP, DISTURBED")
    still = report(still_rows, still_flags, "[2] POWERED, UNDISTURBED")
    push = report(push_rows, push_flags, "[3] POWERED, DISTURBED")

    print()
    if push:
        print("THRASHED IN FOLLOWER MODE, with no drag mode anywhere in the run.")
        print("So leader mode and the 0x159 teaching broadcast are not the")
        print("cause. What backdrive.py hit is a powered gripper being")
        print("back-driven, and it would do the same sitting idle.")
        print()
        print("That makes it a gripper tuning or stiction problem, not a CAN")
        print("one. The fix for backdrive.py is to leave the jaws limp, which")
        print("costs nothing there - you cannot read a commanded position")
        print("during drag anyway, only the measured one on 0x159.")
    elif still:
        print("Thrashed while POWERED AND UNDISTURBED, which contradicts the")
        print("earlier 19 s null. Something other than the disturbance is")
        print("driving this - re-run to check it repeats before believing it.")
    else:
        print("Did NOT thrash in follower mode, even when back-driven")
        print(f"mid-travel at {HOLD_AT_M:+.4f} m.")
        print()
        print("That makes drag mode part of the mechanism after all: the same")
        print("disturbance on the same powered gripper, held clear of its")
        print("stops, is quiet here and was not quiet in leader mode. Re-run")
        print("probe_leader_gripper.py with ENABLE_GRIPPER = True and disturb")
        print("the jaws deliberately to confirm it reproduces there on demand.")
        print()
        print("Two things to check before trusting this:")
        print("  - phase [2] warned if the jaws never reached mid-travel. On")
        print("    the closed stop they cannot overshoot, and a quiet phase 3")
        print("    means nothing. That is what made the first run of this")
        print("    script a false negative.")
        print("  - phase [1]: if the limp jaws barely moved either, they were")
        print("    not worked hard enough for phase 3 to mean anything.")

except KeyboardInterrupt:
    print("\nAborted.")

finally:
    # Leave the jaws limp - that is the state that cannot chase anything, and
    # it is where gripper_calibrate.py expects to start. The arm's motors were
    # never enabled, so there is nothing holding to take away.
    try:
        gripper.disable_gripper()
    except Exception:                             # noqa: BLE001 - cleanup
        pass
    robot.disconnect()
    print("Disconnected. Jaws left limp; the arm was never enabled.")
