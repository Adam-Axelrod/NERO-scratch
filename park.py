"""Park the NERO arm, de-energise the motors and close the session.

This is the one script here that calls `robot.disable()`. Every other script
refuses to, and says so in its finally block, because the arm has no holding
brakes: disabling the motors removes the only thing holding it up. That is
exactly what you want at the end of the day - but only from a pose the arm can
hold with no torque at all.

So the order matters, and it is:

  1. follower mode      - out of drag mode if it was left there, feedback on
  2. move to PARK       - a low, folded pose that gravity cannot pull further
  3. disable            - motors let go; the arm is now limp
  4. watch it settle    - measure how far each joint actually moved on letting
                          go, which is the only honest test of whether PARK is
                          a resting pose or merely a pose
  5. disconnect

THE ARM WILL SAG WHEN THE MOTORS LET GO, and how far depends entirely on PARK.
A well chosen park pose gives a degree or two of backlash take-up. A bad one
drops the arm through its whole range onto the bench. Step 4 tells you which
one you have; run this once with the workspace clear and watch it before you
trust it.

There is no way to make step 3 safe in software. The stop that exists
(`electronic_emergency_stop()`) is a damped stop with the motors still
energised, which is the opposite of what this script is for, and there is no
hardware e-stop to fall back on. The safeguard here is the pose and the
confirmation prompt, nothing else.

"Unenergised" has two levels, and only the first is what this script does:

  disable()          the joint motors stop drawing current and hold nothing.
                     The controller stays powered and stays on CAN, so the arm
                     still reports its pose and still answers requests.
  power off at PSU   everything dead. Safe ONLY once the arm is limp and has
                     already settled - at that point there is nothing left to
                     fall. Doing it while the motors are still holding is what
                     drops the arm, and that is the case release_can.py and
                     recover.py are warning about, not this one.

For an overnight shutdown you generally want both: run this, watch it settle,
then switch off. Firmware >= 1.12 powers up in follower mode with CAN push
already on, so nothing needs undoing in the morning.

If the arm is already resting somewhere you like - dragged there by hand with
backdrive.py, or propped on the bench - set MOVE_TO_PARK = False and this
skips straight to letting go.

Run: .venv\\Scripts\\python.exe park.py
"""

import math
import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW
from pyAgxArm.api.constants import (
    ROBOT_JOINT_LIMIT_PRESET_DEG,
    ROBOT_JOINT_NAME,
)

# =====================================================================
# EDIT THIS PART
# =====================================================================

# The pose to park in, in DEGREES (the SDK wants radians; this converts).
#
# This is wave.py's REST pose - low and folded. It is a starting point, not a
# guarantee: whether it holds with no torque depends on your bench, the tool on
# the flange and anything the gripper is carrying. Step 4 measures it.
#
# To capture a better one: run backdrive.py, push the arm into a pose it will
# happily sit in when you stop supporting it, and copy the printed numbers here.
PARK = [0.46, -100.12, 0.00, -59.04, 0.58, -0.09, -22.03]

# False when the arm is already where you want it and you only want to let go.
# Nothing moves under power in that case - the sag in step 4 still happens.
MOVE_TO_PARK = True

PARK_SPEED_PERCENT = 15   # slow. This move usually ends near the bench.
MOVE_TIMEOUT = 15.0       # a full fold from an extended pose is not quick

# Disable the gripper too. Off by default because a gripper that is holding
# something drops it when the driver lets go, and the jaws become back-drivable
# rather than parked. Unlike in drag mode, disabling here sticks: the enable bit
# that re-enables the driver rides on the leader broadcast (see backdrive.py),
# and follower mode does not broadcast. The first move_gripper_* command in the
# morning re-enables it anyway, so there is nothing to undo.
DISABLE_GRIPPER = False

SETTLE_WATCH = 4.0        # seconds to watch the arm after the motors let go
SAG_NOTABLE_DEG = 2.0     # per-joint movement worth calling out in the report

# Poses captured by dragging can sit a fraction past the SDK's nominal limits -
# same allowance wave.py makes, for the same reason.
CAPTURE_TOLERANCE_DEG = 2.0

# =====================================================================
# BELOW HERE IS PLUMBING
# =====================================================================

JOINT_LIMITS_DEG = [
    tuple(ROBOT_JOINT_LIMIT_PRESET_DEG["nero"][name])
    for name in ROBOT_JOINT_NAME["nero"]
]
JOINT_NUMS = len(JOINT_LIMITS_DEG)


def check_pose(pose, label):
    """Return `pose` clamped into the joint limits, in degrees."""
    if len(pose) != JOINT_NUMS:
        raise SystemExit(
            f"{label}: expected {JOINT_NUMS} joint angles, got {len(pose)}."
        )
    clamped_pose = []
    for i, (angle, (lo, hi)) in enumerate(zip(pose, JOINT_LIMITS_DEG), start=1):
        if not (lo - CAPTURE_TOLERANCE_DEG) <= angle <= (hi + CAPTURE_TOLERANCE_DEG):
            raise SystemExit(
                f"{label}: j{i} = {angle:+.2f} deg is outside [{lo:+.2f}, "
                f"{hi:+.2f}]."
            )
        angle_clamped = min(max(angle, lo), hi)
        if angle_clamped != angle:
            print(f"{label}: j{i} {angle:+.2f} -> {angle_clamped:+.2f} deg "
                  f"(clamped to limit)")
        clamped_pose.append(angle_clamped)
    return clamped_pose


def format_angles(angles_deg):
    return "  ".join(f"j{i}{a:+8.2f}" for i, a in enumerate(angles_deg, start=1))


def read_pose_deg(robot):
    """Current joint angles in degrees, or None if nothing is being reported."""
    angles = robot.get_joint_angles()
    if angles is None:
        return None
    return [math.degrees(a) for a in angles.msg]


def wait_motion_done(robot, timeout=MOVE_TIMEOUT, poll_interval=0.05):
    """Block until motion_status reports 0, or `timeout` elapses."""
    time.sleep(0.5)   # motion_status does not leave 0 instantly
    start = time.monotonic()
    while True:
        status = robot.get_arm_status()
        if status is not None and getattr(status.msg, "motion_status", None) == 0:
            return True
        if time.monotonic() - start > timeout:
            print(f"    ! move did not finish within {timeout:.1f} s")
            return False
        time.sleep(poll_interval)


def confirm(prompt):
    """Wait at a step that moves the arm or lets go of it.

    Enter continues, Ctrl+C aborts - the same prompt shake.py uses, so every
    prompt in this directory behaves the same way. The gate is the deliberate
    keypress and the warning printed above it, not the word typed: a prompt
    that answers "no" to a bare Enter is a prompt people abort by accident.
    """
    try:
        input(prompt)
    except EOFError:
        # Nothing is there to answer. Never read that as consent - the next
        # step either moves the arm or takes away what is holding it up.
        print("\n    No terminal to confirm at (stdin is closed). Nothing has")
        print("    been let go; the motors are still holding.")
        raise SystemExit(1)


# --- validate before touching the arm --------------------------------

PARK = check_pose(PARK, "PARK")

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)

print("[1] Connecting ...")
try:
    robot.connect()
except Exception as exc:                          # noqa: BLE001 - diagnostic
    print(f"    Could not open the bus: {exc}\n")
    print("    Something else holds the CAN adapter - most likely a script")
    print("    still running in another terminal. Stop it and try again.")
    raise SystemExit(1)

stopped = False
disabled = False
try:
    fw = robot.get_firmware(timeout=5.0)
    if fw is None:
        raise SystemExit(
            "No reply from arm - is it powered? Run probe_arm.py first.\n"
            "If it is powered and silent it may be stuck in leader mode with\n"
            "CAN reporting off: recover.py fixes that. Nothing here can park\n"
            "an arm it cannot talk to."
        )
    print("    Connected. firmware:", fw["software_version"])

    # Follower mode first. If the last session left the arm in leader (drag)
    # mode then CAN push is off, get_joint_angles() is stale, and move_j has
    # nothing driving it - so everything below would be working blind.
    print("\n[2] Asserting follower mode ...")
    robot.set_follower_mode()
    time.sleep(1.0)

    pose = read_pose_deg(robot)
    if pose is None:
        print("    No joint feedback. The pose below cannot be read, so the")
        print("    settle check in step 4 will have nothing to compare.")
        print("    Run recover.py first if you want that check.")
    else:
        print("    Now at:", format_angles(pose))

    if MOVE_TO_PARK:
        print("\n[3] Moving to the park pose.")
        print("    PARK  :", format_angles(PARK))
        print()
        print("    THIS MOVES THE ARM, at "
              f"{PARK_SPEED_PERCENT}% speed, ending low near the bench.")
        print("    Clear the workspace and keep hands out of it.")
        confirm("    Press Enter to move to park (Ctrl+C to abort): ")

        deadline = time.monotonic() + 5.0
        while not robot.enable():
            if time.monotonic() > deadline:
                raise SystemExit("Motors did not enable within 5 s.")
            time.sleep(0.01)
        robot.set_speed_percent(PARK_SPEED_PERCENT)
        robot.move_j([math.radians(a) for a in PARK])
        wait_motion_done(robot)

        pose = read_pose_deg(robot)
        if pose is None:
            print("    Arrived (no feedback to confirm the pose).")
        else:
            print("    Arrived:", format_angles(pose))
            worst = max(abs(a - b) for a, b in zip(pose, PARK))
            if worst > 5.0:
                # Worth knowing before letting go: the arm is not where the
                # park pose was chosen to be, so whatever made that pose stable
                # may not apply here.
                print(f"    ! furthest joint is {worst:.1f} deg off PARK.")
                print("      Something stopped the move short - an obstruction,")
                print("      a joint limit, or the timeout above. Check the arm")
                print("      is actually resting before going on.")
    else:
        print("\n[3] MOVE_TO_PARK is off - parking in the current pose.")

    # --- the point of no return --------------------------------------
    print("\n[4] Disabling the motors.")
    print()
    print("    THE ARM GOES LIMP. It has no holding brakes, so from here it is")
    print("    held up by its own pose and nothing else. If it is not resting")
    print("    in something stable it WILL fall, and the answer is to stop now")
    print("    and pick a better PARK - not to catch it.")
    print()
    print("    Stand clear, keep the area under the arm empty.")
    confirm("    Press Enter to let go (Ctrl+C to abort): ")

    before = read_pose_deg(robot)

    deadline = time.monotonic() + 5.0
    while not robot.disable():
        if time.monotonic() > deadline:
            # The arm is still holding itself, which is the safe failure. Say
            # so plainly rather than leaving it ambiguous.
            raise SystemExit(
                "    Motors did NOT disable within 5 s - they are still\n"
                "    holding, so nothing has been let go. Do not power off:\n"
                "    that would drop the arm. Support it by hand first."
            )
        time.sleep(0.05)
    disabled = True
    print("    Motors disabled.")

    enabled_list = robot.get_joints_enable_status_list()
    if enabled_list is not None and any(enabled_list):
        still_on = [i for i, on in enumerate(enabled_list, start=1) if on]
        print(f"    ! joints still reporting enabled: {still_on}")
        print("      Treat the arm as live and do not power off.")

    # --- did the park pose actually hold? ----------------------------
    print(f"\n[5] Watching it settle for {SETTLE_WATCH:.0f} s ...")
    if before is None:
        print("    No feedback before the disable, so there is nothing to")
        print("    compare against. Look at the arm.")
    else:
        worst_seen = [0.0] * JOINT_NUMS
        end = time.monotonic() + SETTLE_WATCH
        while time.monotonic() < end:
            now_pose = read_pose_deg(robot)
            if now_pose is not None:
                worst_seen = [
                    max(w, abs(n - b))
                    for w, n, b in zip(worst_seen, now_pose, before)
                ]
            time.sleep(0.1)

        after = read_pose_deg(robot)
        if after is not None:
            print("    Resting at:", format_angles(after))
        moved = [
            (i, d) for i, d in enumerate(worst_seen, start=1)
            if d >= SAG_NOTABLE_DEG
        ]
        if not moved:
            print(f"    Sag under {SAG_NOTABLE_DEG:.0f} deg on every joint - "
                  f"this park pose holds itself.")
        else:
            print("    Sag on letting go:")
            for i, d in moved:
                print(f"      j{i}  {d:+.1f} deg")
            print("    That is how far it fell with no torque. If it is more")
            print("    than backlash, PARK is not a resting pose - capture a")
            print("    lower one with backdrive.py before relying on this.")

    if DISABLE_GRIPPER:
        print("\n[6] Disabling the gripper ...")
        gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
        time.sleep(0.5)
        # init_effector() succeeds with no gripper fitted and the status frame
        # arrives either way (0x2A8 is the controller's, not the gripper's), so
        # this reports what it was told and proves nothing about what is there.
        if gripper.disable_gripper():
            print("    Gripper disabled - the jaws are back-drivable now.")
        else:
            print("    Gripper did not confirm disabled. If one is fitted and")
            print("    holding something, it may still be holding it.")

except KeyboardInterrupt:
    # Only reachable while the motors are still enabled - once disabled there
    # is nothing left to stop. Damped stop, then reset to clear the latch.
    print("\n\nInterrupted - sending emergency stop.")
    robot.electronic_emergency_stop()
    stopped = True

finally:
    if stopped:
        time.sleep(1.0)
        robot.reset()
        print("Arm reset. Motors are still enabled and holding - nothing was")
        print("parked, so do not power off.")

    robot.disconnect()
    print("\nDisconnected, CAN adapter free.")

    if disabled:
        print()
        print("The arm is unenergised and limp. It is safe to switch off the")
        print("supply now: with no torque left there is nothing to drop.")
        print("It powers back up in follower mode with CAN push already on,")
        print("so enable_feedback.py is enough to check it in the morning.")
    else:
        print("Motors were left ENABLED and holding - the arm was not parked.")
