"""Play a waypoint trajectory on the NERO arm - scaffold for a "wave" motion.

THIS MOVES THE ARM. Everything except the waypoints is already wired up:
connect, enable, joint-limit checking, speed, waiting for each move to finish,
Ctrl+C handling and clean shutdown.

>>> TO USE: edit HOME, WAYPOINTS and REST below, in DEGREES. That is the only
>>> part you need to work out. Start with SPEED_PERCENT low and DRY_RUN = True.

The run is: HOME -> WAYPOINTS x CYCLES -> REST.

Run: .venv\\Scripts\\python.exe wave.py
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
# Anything out of range is caught before the arm is enabled, so it is safe to
# guess and iterate.

# Pose the arm moves to first, before starting the wave.
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# Pose the arm finishes in, after the last cycle. Kept separate from HOME so
# you can park it somewhere low and stable rather than back at the start.
REST = [0.46, -100.12, 0.00, -59.04, 0.58, -0.09, -22.03]

# The wave itself: the arm moves through these in order, then repeats.
# A wave is usually one "arm raised" posture with the wrist rocking either side
# of it, so the first waypoint sets the posture and the rest differ only in the
# wrist joint. Two waypoints is enough to start.
#
# backdrive.py prints poses in these same units, so you can drag the arm into a
# pose by hand and copy the numbers straight in here.
WAYPOINTS = [
    # [j1,  j2,  j3,  j4,  j5,  j6,  j7],   degrees
    [-17.29, 22.65, -69.31, -32.34, -5.96, 2.81, 22.37],   # TODO: wave, one side
    [-26.33, -24.97, -79.16, -15.84, 22.57, -28.05, 22.48],   # TODO: wave, other side
]


CYCLES = 3              # how many times to run through WAYPOINTS
SPEED_PERCENT = 20      # 0-100. Raise only once the shape looks right.
DWELL = 0.0             # extra seconds to hold at each waypoint
MOVE_TIMEOUT = 8.0      # give up waiting for a single move after this long

# Poses captured by dragging the arm can sit past the SDK's nominal limits -
# the arm's real range is wider than the preset, by at least a degree on j2 and
# j4 in practice. Overshoot up to this many degrees is clamped to the limit
# with a note; more than this is treated as a mistake and stops the script.
# Typos are normally tens of degrees out, so they still get caught.
CAPTURE_TOLERANCE_DEG = 2.0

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


def to_radians(pose_deg):
    """move_j() takes radians; the waypoints above are in degrees."""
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


# --- validate before touching the arm --------------------------------

HOME = check_pose(HOME, "HOME")
REST = check_pose(REST, "REST")
WAYPOINTS = [
    check_pose(wp, f"WAYPOINTS[{n}]") for n, wp in enumerate(WAYPOINTS)
]

if not WAYPOINTS:
    raise SystemExit("WAYPOINTS is empty - nothing to play.")

if all(wp == WAYPOINTS[0] for wp in WAYPOINTS):
    print("Note: every waypoint is identical, so the arm will not move.\n")

print(f"{len(WAYPOINTS)} waypoint(s) x {CYCLES} cycle(s) at "
      f"{SPEED_PERCENT}% speed. Angles in degrees.")
if DRY_RUN:
    print("DRY_RUN is on - printing the trajectory only, the arm will not "
          "move.\n")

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

    goto(robot, HOME, "home")

    for cycle in range(1, CYCLES + 1):
        print(f"cycle {cycle}/{CYCLES}")
        for n, wp in enumerate(WAYPOINTS, start=1):
            goto(robot, wp, f"waypoint {n}")

    goto(robot, REST, "rest")
    print("Done.")

except KeyboardInterrupt:
    # Damped stop. This is the only stop available - there is no hardware
    # e-stop and no holding brakes, so never cut power instead.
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
