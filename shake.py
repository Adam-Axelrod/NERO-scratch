"""Offer the gripper to a person, grip, shake, and let go - NERO arm.

THIS MOVES THE ARM WITH A PERSON ATTACHED TO IT. Read this before running.

The arm has no hardware e-stop and no holding brakes. Ctrl+C sends a damped
electronic stop over CAN, which is the only stop there is, and it needs the bus
to be alive. Someone other than the person being shaken should have a hand on
the keyboard.

Two consequences shape this script:
  - the gripper is never commanded shut. It closes to GRIP_OPENING_M, a fixed
    opening you set wider than the hand it is holding, so it cannot squeeze.
    There is no force control on this effector - position is the only limit.
  - the shake is a small offset either side of one pose (SHAKE_DELTA), not a
    trajectory between two captured poses. A wrong sign gives you a smaller
    wrong motion rather than a swing across the table.

>>> TO USE: capture OFFER with backdrive.py, set GRIP_OPENING_M by measuring the
>>> hand, and leave DRY_RUN = True until the printed trajectory looks right.

The run is: HOME -> OFFER (open) -> [wait for Enter] -> grip -> shake x SHAKES
-> release -> OFFER -> REST.

Run: .venv\\Scripts\\python.exe shake.py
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

# Joint angles in DEGREES, 7 per pose: [j1, j2, j3, j4, j5, j6, j7]
# (the SDK wants radians - this script converts for you)
#
# Software limits (deg) - note j4 and j6 are NOT symmetric:
#   j1 -155 .. +155         j5 -158 .. +158
#   j2 -100 .. +100         j6  -42 ..  +55
#   j3 -158 .. +158         j7  -90 ..  +90
#   j4  -58 .. +123
#
# Every pose, including the two ends of the shake, is checked before the arm is
# enabled, so it is safe to guess and iterate.

# Pose the arm moves to first.
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# Pose the arm finishes in. Low and stable rather than back at HOME.
REST = [0.46, -100.12, 0.00, -59.04, 0.58, -0.09, -22.03]

# The handshake pose: gripper out in front of the arm at about the height of a
# standing person's hand, jaws vertical so a hand slides in edge-on.
#
# TODO: capture this with backdrive.py. Drag the arm until the gripper is where
# you would put your own hand, then copy the printed degrees straight in here.
# The numbers below are a placeholder shape, not a measured pose - they will not
# match your table, and OFFER is the one pose whose geometry this script cannot
# check for you.
OFFER = [-36.33, -58.20, -151.05, 91.14, 46.25, -36.84, 14.52]

# The shake itself: added to and subtracted from OFFER to make the two ends of
# the motion. Degrees, same joint order. Keep the total swing small - a real
# handshake is a few centimetres of vertical travel, not a wave.
#
# j4 alone swings the hand through a vertical arc, which is the handshake part.
# Add a little j2 in the opposite sense if the arc drags the hand towards or
# away from the person as it rises.
SHAKE_DELTA = [0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0]

SHAKES = 3              # up-down pairs
SPEED_PERCENT = 15      # 0-100. Lower than wave.py on purpose - a person is
                        # inside the gripper. Raise only if the shake is limp.
DWELL = 0.0             # extra seconds to hold at each end of the shake
MOVE_TIMEOUT = 8.0      # give up waiting for a single move after this long

# Gripper opening in metres. GRIP_OPEN_M is the mouth the hand goes into;
# GRIP_OPENING_M is what it closes to. Set GRIP_OPENING_M by measuring across
# the hand you are shaking and taking a couple of millimetres off - enough for
# the jaws to be felt, not enough to compress. Never set it to 0.
GRIP_OPEN_M = 0.070
GRIP_OPENING_M = 0.045
GRIP_SETTLE = 1.0       # seconds to let the gripper reach a commanded opening

# Force cap in newtons for every gripper command. The jaws stall against a hand
# rather than driving through it, so this is the second limit after the opening
# itself. Low on purpose - it only has to hold, not clamp.
GRIP_FORCE_N = 0.5

# How close the jaws must get to a commanded opening to count as having
# reached it. Closing stops short whenever there is a hand in the way, which is
# the point; a *release* that stops short is a stuck gripper.
GRIP_TOLERANCE_M = 0.005

# Skip the gripper entirely and shake with whatever is already on the flange.
# Also the fallback if init_effector() fails.
USE_GRIPPER = True

# Print the trajectory and check the limits, but never move. Leave this True
# until the numbers look right, then set it to False.
DRY_RUN = False

# =====================================================================
# BELOW HERE IS PLUMBING - you should not need to change it
# =====================================================================

JOINT_LIMITS_DEG = [
    tuple(ROBOT_JOINT_LIMIT_PRESET_DEG["nero"][name])
    for name in ROBOT_JOINT_NAME["nero"]
]
JOINT_NUMS = len(JOINT_LIMITS_DEG)

# Poses captured by dragging the arm can sit past the SDK's nominal limits -
# the arm's real range is wider than the preset, by at least a degree on j2 and
# j4 in practice. Overshoot up to this many degrees is clamped to the limit
# with a note; more than this is treated as a mistake and stops the script.
CAPTURE_TOLERANCE_DEG = 2.0

# A handshake that swings further than this per joint is a typo, not a
# handshake. Caught before the limit check so the message is the useful one.
MAX_SHAKE_DELTA_DEG = 20.0


def check_pose(pose, label):
    """Return `pose` clamped into the joint limits, in degrees.

    Checked in degrees against the SDK's own degree presets. Those convert to
    values just inside the radian limits the arm enforces, so a pose that
    passes here cannot trip the arm's own limit check after conversion.

    A small overshoot (CAPTURE_TOLERANCE_DEG) is clamped rather than rejected,
    because poses captured by dragging the arm routinely land a fraction
    outside the preset. Anything further out raises SystemExit.
    """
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


def offset_pose(pose_deg, delta_deg, sign):
    return [a + sign * d for a, d in zip(pose_deg, delta_deg)]


def to_radians(pose_deg):
    """move_j() takes radians; the poses above are in degrees."""
    return [math.radians(a) for a in pose_deg]


def wait_motion_done(robot, timeout=MOVE_TIMEOUT, poll_interval=0.05):
    """Block until the arm reports motion_status == 0, or `timeout` elapses.

    The arm does not leave motion_status 0 instantly after a move command, so
    give it a moment before believing the first reading.
    """
    time.sleep(0.5)
    start = time.monotonic()
    while True:
        status = robot.get_arm_status()
        if status is not None and getattr(status.msg, "motion_status", None) == 0:
            return True
        if time.monotonic() - start > timeout:
            print(f"    ! move did not finish within {timeout:.1f}s")
            return False
        time.sleep(poll_interval)


def goto(robot, pose_deg, label):
    print(f"  {label}: " + "  ".join(f"{a:+7.2f}" for a in pose_deg))
    if DRY_RUN:
        return
    robot.move_j(to_radians(pose_deg))
    wait_motion_done(robot)
    if DWELL:
        time.sleep(DWELL)


def check_gripper(effector):
    """Return the effector if it is actually reporting and usable, else None.

    init_effector() only attaches a driver. It succeeds with no gripper fitted,
    and move_gripper_m() just posts a CAN frame and returns - neither of them
    can fail loudly. So the only evidence a gripper exists and will hold
    anything is its 0x2A8 feedback, which is what this reads.

    An unverified gripper is not a small problem here: it means the script
    would close on a hand it cannot confirm it is holding, then shake it.
    gripper_check.py diagnoses whatever this rejects.
    """
    if effector is None:
        return None
    time.sleep(1.0)   # let the read thread catch a frame
    gs = effector.get_gripper_status()
    if gs is None:
        print("  gripper: no feedback (0x2A8 absent) - not fitted, unpowered, "
              "or off the CAN chain.")
        return None
    f = gs.msg.foc_status
    if not f.homing_status:
        print("  gripper: never zeroed - position commands have no reference.")
        return None
    if f.driver_error_status or f.driver_overcurrent or f.voltage_too_low:
        print("  gripper: driver reports an error.")
        return None
    if gs.msg.mode != "width":
        # move_gripper_m() sends the width enable code, so this normally
        # corrects itself - but say so, because GRIP_* are metres.
        print(f"  gripper: in {gs.msg.mode} mode, switching to width.")
    print(f"  gripper: reporting {gs.msg.value:.4f} m at {gs.hz:.0f} Hz.")
    return effector


def set_gripper(effector, opening_m, label):
    """Command an opening and confirm the jaws reached it. Returns bool."""
    print(f"  gripper {label}: {opening_m * 1000:.0f} mm")
    if DRY_RUN or effector is None:
        return DRY_RUN
    effector.move_gripper_m(opening_m, force=GRIP_FORCE_N)
    time.sleep(GRIP_SETTLE)
    gs = effector.get_gripper_status()
    if gs is None:
        print("    ! gripper stopped reporting")
        return False
    error = abs(gs.msg.value - opening_m)
    if error > GRIP_TOLERANCE_M:
        # Expected when closing on a hand: the jaws stall on it early. That is
        # a held hand, not a fault, so report the number and let the caller
        # decide - only a *release* that does not reach its target is serious.
        print(f"    gripper stopped at {gs.msg.value:.4f} m "
              f"({error * 1000:.0f} mm short of target)")
        return False
    return True


# --- validate before touching the arm --------------------------------

if len(SHAKE_DELTA) != JOINT_NUMS:
    raise SystemExit(
        f"SHAKE_DELTA: expected {JOINT_NUMS} offsets, got {len(SHAKE_DELTA)}."
    )
for i, d in enumerate(SHAKE_DELTA, start=1):
    if abs(d) > MAX_SHAKE_DELTA_DEG:
        raise SystemExit(
            f"SHAKE_DELTA: j{i} = {d:+.2f} deg swings further than "
            f"{MAX_SHAKE_DELTA_DEG:.0f} deg either side of OFFER. That is a "
            f"throw, not a handshake."
        )
if not any(SHAKE_DELTA):
    print("Note: SHAKE_DELTA is all zeros, so the arm will grip but not shake.\n")

if GRIP_OPENING_M <= 0:
    raise SystemExit(
        "GRIP_OPENING_M must be greater than 0 - a hand is going in there."
    )
if GRIP_OPENING_M >= GRIP_OPEN_M:
    raise SystemExit(
        f"GRIP_OPENING_M ({GRIP_OPENING_M:.3f} m) must be smaller than "
        f"GRIP_OPEN_M ({GRIP_OPEN_M:.3f} m), or the gripper never closes."
    )

HOME = check_pose(HOME, "HOME")
REST = check_pose(REST, "REST")
OFFER = check_pose(OFFER, "OFFER")
SHAKE_UP = check_pose(offset_pose(OFFER, SHAKE_DELTA, +1), "OFFER + SHAKE_DELTA")
SHAKE_DOWN = check_pose(offset_pose(OFFER, SHAKE_DELTA, -1), "OFFER - SHAKE_DELTA")

print(f"{SHAKES} shake(s) at {SPEED_PERCENT}% speed, closing to "
      f"{GRIP_OPENING_M * 1000:.0f} mm. Angles in degrees.")
if DRY_RUN:
    print("DRY_RUN is on - printing the trajectory only, the arm will not "
          "move.\n")
else:
    print("DRY_RUN is off - THE ARM WILL MOVE. Ctrl+C stops it.\n")

# --- connect and run -------------------------------------------------

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)

if not DRY_RUN:
    robot.connect()

effector = None
stopped = False
try:
    if not DRY_RUN:
        deadline = time.monotonic() + 5.0
        while not robot.enable():
            if time.monotonic() > deadline:
                raise SystemExit("Motors did not enable within 5 s.")
            time.sleep(0.01)
        print("Motors enabled.")
        robot.set_speed_percent(SPEED_PERCENT)

        if USE_GRIPPER:
            try:
                effector = robot.init_effector(
                    robot.OPTIONS.EFFECTOR.AGX_GRIPPER
                )
            except Exception as exc:
                print(f"Gripper unavailable ({exc}).")
            effector = check_gripper(effector)

    # No usable gripper is not a reason to stop - a handshake where the person
    # holds the gripper and can let go whenever they like is the *safer* of the
    # two. What must not happen is shaking while wrongly believing the hand is
    # held, so this is decided once, here, and announced.
    holding = effector is not None or DRY_RUN
    if not holding:
        print("\nNo usable gripper - shaking WITHOUT gripping. Hold the "
              "gripper yourself and let go whenever you want.")
        print("Run gripper_check.py to find out why.\n")

    goto(robot, HOME, "home")

    # Open first, then reach out. Reaching towards someone with the jaws
    # already closing is the wrong order to do this in.
    set_gripper(effector, GRIP_OPEN_M, "open")
    goto(robot, OFFER, "offer")

    if not DRY_RUN:
        input("  Put your hand in the gripper, then press Enter "
              "(Ctrl+C to abort): ")

    if holding:
        # Stopping short here means the jaws met the hand, which is the whole
        # idea. Reaching the target exactly is the suspicious case: nothing was
        # in the way, so there is nothing to shake.
        if set_gripper(effector, GRIP_OPENING_M, "grip") and not DRY_RUN:
            print("    note: jaws closed to the full target - no hand felt.")

    for n in range(1, SHAKES + 1):
        print(f"shake {n}/{SHAKES}")
        goto(robot, SHAKE_UP, "up")
        goto(robot, SHAKE_DOWN, "down")

    # Back to the middle before letting go, so the hand comes out level.
    goto(robot, OFFER, "offer")
    if holding and not set_gripper(effector, GRIP_OPEN_M, "release"):
        # The one gripper failure that traps a person. Say so plainly and
        # leave the arm where it is rather than driving on to REST.
        raise SystemExit(
            "\nGRIPPER DID NOT OPEN - a hand may still be held. The arm is "
            "stopped here.\nOpen the jaws by hand, or run gripper_check.py "
            "with MOVE_JAWS = True."
        )

    if not DRY_RUN:
        input("  Take your hand out, then press Enter: ")

    goto(robot, REST, "rest")
    print("Done.")

except KeyboardInterrupt:
    # Damped stop. This is the only stop available - there is no hardware
    # e-stop and no holding brakes, so never cut power instead. Note the
    # gripper keeps whatever opening it was last commanded, so a stop mid-shake
    # leaves the hand held: reset() below, then open it by hand or rerun.
    print("\nInterrupted - sending emergency stop.")
    if not DRY_RUN:
        robot.electronic_emergency_stop()
        stopped = True

finally:
    if not DRY_RUN:
        if stopped:
            # The arm stays latched after a stop until it is reset.
            time.sleep(1.0)
            robot.reset()
            print("Arm reset.")
        # Deliberately not calling robot.disable(): with no holding brakes,
        # disabling the motors lets the arm fall under its own weight.
        robot.disconnect()
