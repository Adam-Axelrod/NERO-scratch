"""Put the NERO arm into zero-force drag mode and print the joint angles.

Enters leader mode, which holds the arm against gravity but offers no
resistance to being pushed. Prints all joint angles plus the gripper reading at
~5 Hz. Ctrl+C leaves drag mode.

The motors stay ON the whole time - they are what holds the arm up, and there
are no holding brakes, so do not cut power while dragging.

The gripper is sent limp before drag starts. A powered gripper thrashes in
leader mode the moment anything disturbs its jaws - the three conditions and
the controls that isolate each of them are in probe_leader_gripper.py. Limp
jaws still report their position, so the reading below does not suffer for it.

The gripper has to be read from a different CAN ID once drag starts. Measured
on firmware 1.20, by moving the jaws by hand and watching both feeds:

- 0x2A8, get_gripper_status(), is the gripper's own status. Live in follower
  mode, frozen from the moment leader mode starts, because leader mode turns
  active CAN reporting off and the getter returns its last decoded frame
  forever rather than None. It reads correctly again on the next run, which is
  what makes the stale value look plausible.
- 0x159, get_gripper_ctrl_states(), keeps arriving during drag and its value
  follows the jaws when they are moved by hand.
- there is no way to turn reporting back on for 0x2A8: set_normal_mode() is a
  no-op on >= 1.12 and the driver exposes no other feedback-enable call.

Run: .venv\\Scripts\\python.exe backdrive.py
"""

import math
import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

PRINT_HZ = 5.0

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)


def read_angles():
    """Return the joint angles in radians, or None.

    Leader mode turns active CAN reporting off, so the normal joint feedback
    stops arriving - but get_joint_angles() keeps handing back the last frame
    it decoded rather than None, so a dead feed reads as a plausible frozen
    pose. The leader joint messages are what carry live values while dragging,
    so try those first and only fall back.
    """
    fb = robot.get_leader_joint_angles()
    if fb is None:
        fb = robot.get_joint_angles()
    return None if fb is None else fb.msg


def format_angles(angles):
    """Joint angles arrive in radians; show degrees."""
    return " ".join(
        f"j{i}{math.degrees(a):+8.2f}" for i, a in enumerate(angles, start=1)
    )


# status_code on 0x159 names the mode, and the mode sets the scaling - see
# format_gripper(). Values from move_gripper_m()/move_gripper_deg().
WIDTH_CODE = 1
ANGLE_CODE = 5


def format_gripper():
    """The gripper reading, taken from whichever feed is live.

    0x2A8 is the gripper's own status and is live in follower mode, but leader
    mode turns active CAN reporting off and the getter keeps handing back its
    last decoded frame, so it freezes on entering drag - correct value, stale.
    0x159 keeps arriving during drag and its value tracks the jaws (confirmed
    by moving them by hand), so that is the feed to read while dragging.

    Mind the scaling on 0x159. The decoder multiplies the raw count by 1e-6
    unconditionally, but the encoding depends on the mode `status_code` names:
    width is 1e6 counts per metre, so it decodes correctly, while angle is 1e3
    counts per degree, so it decodes 1000x too small and has to be scaled back.
    """
    if entered_drag:
        gcs = gripper.get_gripper_ctrl_states()
        if gcs is None:
            return "grip       -- (no 0x159)"
        stamp = f"t={gcs.timestamp % 100:05.2f}"
        if gcs.msg.status_code == ANGLE_CODE:
            return f"grip{gcs.msg.value * 1e3:+8.2f} deg  {stamp}"
        if gcs.msg.status_code == WIDTH_CODE:
            return f"grip{gcs.msg.value:+8.4f} m    {stamp}"
        # Unknown mode: the scaling is a guess, so show the raw decode and the
        # code rather than dressing it up in a unit it may not be in.
        return f"grip{gcs.msg.value:+8.4f} sc={gcs.msg.status_code}  {stamp}"

    gs = gripper.get_gripper_status()
    if gs is None:
        return "grip       -- (no 0x2A8)"
    unit = "deg" if gs.msg.mode == "angle" else "m"
    return f"grip{gs.msg.value:+8.4f} {unit:4s} t={gs.timestamp % 100:05.2f}"


robot.connect()

entered_drag = False
try:
    # Follower mode is the power-up default and is what makes the controller
    # push feedback frames at all - without it the reads below return None.
    robot.set_follower_mode()
    time.sleep(1.0)

    gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
    time.sleep(1.5)

    angles = read_angles()
    print("Before drag :", format_angles(angles) if angles else "(no feedback)")
    print("             ", format_gripper())

    # Zero-force drag needs the motors ON - they are what holds the arm up.
    while not robot.enable():
        time.sleep(0.01)
    print("Motors enabled - the arm is holding itself.")

    # Send the jaws limp before entering drag. The gripper thrashes in leader
    # mode when three things are true at once, measured in probe_leader_gripper
    # .py and gripper_thrash.py: it is POWERED, it is in LEADER mode, and its
    # jaws are DISTURBED. Any one removed and it stays quiet - powered jaws sat
    # still for 19 s undisturbed, and back-driving them in follower mode just
    # springs them back and settles.
    #
    # Disabling is the only one of the three this script can control. You are
    # about to have both hands on the arm, so bumping the jaws is not something
    # to rely on avoiding, and leader mode is the whole point of being here.
    #
    # Nothing is lost by it. Limp jaws still report their position on 0x159,
    # which is the only gripper feed that stays live in drag anyway - the
    # reading below is unaffected.
    if gripper is not None:
        gripper.disable_gripper()
        time.sleep(0.5)
        gs = gripper.get_gripper_status()
        if gs is None:
            print("No gripper feedback - cannot confirm the jaws are limp.")
        elif gs.msg.foc_status.driver_enable_status:
            print("WARNING: gripper still POWERED after disable_gripper().")
            print("         Keep clear of the jaws - this is the thrash setup.")
        else:
            print("Gripper limp - it reports its position but cannot act on it.")

    robot.set_leader_mode()
    entered_drag = True

    # Let the echo of our own disable frame land before reading 0x159.
    # disable_gripper() transmits on that ID carrying value = 0, and the frame
    # comes back round into the parser's cache, so an immediate read shows
    # 0.0000 m rather than where the jaws actually are.
    time.sleep(0.5)
    print("\nDRAG MODE ACTIVE - move the arm by hand. Ctrl+C to exit.")
    print("Joint angles in degrees.\n")

    while True:
        angles = read_angles()
        if angles is None:
            line = "  (no joint feedback)"
        else:
            line = f"  {format_angles(angles)}   {format_gripper()}"
        print(line.ljust(115), end="\r")
        time.sleep(1.0 / PRINT_HZ)

except KeyboardInterrupt:
    print("\n\nExiting drag mode.")

finally:
    if entered_drag:
        # Follower mode is what leaves drag mode. Keep clear: control goes back
        # to the position controller, which may take up its last commanded pose.
        print("Leaving drag mode - keep hands clear.")
        robot.set_follower_mode()
        time.sleep(0.5)
    # Deliberately not calling robot.disable(): with no holding brakes,
    # disabling the motors lets the arm fall under its own weight.
    robot.disconnect()
    print("Disconnected. Motors left enabled and holding.")
