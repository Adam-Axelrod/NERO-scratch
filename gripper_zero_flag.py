"""Find a way to make the NERO gripper's homing_status flag latch True.

`gripper_calibrate.py` already zeroes this gripper successfully - the reading
drops to ~0.000 m at the closed position and commanded widths then track to
better than half a millimetre. What it cannot do is get the gripper to *admit*
it is zeroed: `homing_status` stays False. That flag matters twice over:
`shake.py` refuses to grip without it, and the controller appears to gate its
leader-mode teaching mapping on it, which is the leading suspect for the
gripper runaway in `backdrive.py`.

The SDK only ever zeroes one way. `calibrate_gripper()` sends set_zero = 0xAE
with status_code = 0x00, which is *disable/width*. The protocol defines eight
status codes, and the zero command carries one of them in the same frame, so
"zero while disabled" is a choice the SDK made rather than the only option.
This walks the width-mode codes and reports which one, if any, sets the flag:

  0x00  disable/width        what calibrate_gripper() sends (the baseline)
  0x01  enable/width         zero with the driver powered
  0x03  enable/clear/width   as above, plus the clear bit
  0x02  disable/clear/width  the clear bit on its own

The angle-mode codes (0x04-0x07) are deliberately left out: sending one would
switch the gripper into angle mode, which changes what `value` means and what
every other script in here would have to do about it.

RESULT, firmware 1.20: none of them. All six variants below - every width-mode
code, with and without the 1 N force AgileX's own demo sends - left the flag
False, and not one drew an ACK on 0x476. The jaws closed to +0.0000 m before
every attempt, so the zero itself kept taking.

Two things that rules out. The decode is not at fault: byte 6 of 0x2A8 is read
unsigned and bit 7 masked off it, and the neighbouring bit 6 tracks
driver_enable_status correctly through every disable and re-enable, so the
byte is being read right and bit 7 is simply never set. And it is not a missing
UI step: the NERO manual's "Set Zero Point" is the arm joints, and it documents
no gripper zeroing at all, while AgileX's protocol doc gives 0xAE as the way to
set this flag - which is what was just sent six ways.

What it does NOT mean is that the gripper is unzeroed. It closes to +0.0000 m
and tracks commanded widths to better than half a millimetre, un-homed flag and
all - so the flag gates nothing on this hardware, and anything that refuses to
run on the strength of it (shake.py) is refusing for no reason.

THE JAWS MOVE, THE ARM DOES NOT. The motors are never enabled and leader mode
is never entered, so nothing swings and there is no runaway to worry about. The
jaws are closed by command rather than by hand - a zero has to be taken at the
fully closed position, and 0.5 N against the stop is how gripper_calibrate.py
already does it (it read +0.0003 m with no error), so there is no reason to put
fingers in a powered gripper.

Run: .venv\\Scripts\\python.exe gripper_zero_flag.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW
from pyAgxArm.protocols.can_protocol.msgs.effector.agx_gripper.default import (
    ArmMsgGripperCtrl,
)

CLOSE_FORCE_N = 0.5     # gentle: enough to reach the stop, not to strain
SETTLE = 1.5
FLAG_WAIT = 2.5         # seconds to wait for homing_status after each attempt

# (status_code, force_mN, name, what it is). Order matters: the baseline goes
# first so a run that fixes itself is attributed to the SDK's own command rather
# than to whichever variant happened to follow it.
#
# force_mN is the second axis, and it is the one AgileX's own documentation
# turned up. Their demo zeroes with GripperCtrl(0, 1000, 0x00, 0xAE) - value 0,
# FORCE 1000 mN, disable, set zero. Both calibrate_gripper() and the first
# version of this sweep left force at 0, so every zero attempted on this arm so
# far has been a frame the demo would not recognise. Whether the firmware cares
# is unknown; it is one byte pair and it has never been tried.
VARIANTS = [
    (0x00, 0, "disable/width, force 0",
     "the baseline - what calibrate_gripper() sends"),
    (0x00, 1000, "disable/width, force 1 N",
     "AgileX's documented demo sequence, force and all"),
    (0x01, 1000, "enable/width, force 1 N",
     "powered, with force"),
    (0x03, 1000, "enable/clear/width, force 1 N",
     "powered, with force, plus the clear bit"),
    (0x01, 0, "enable/width, force 0",
     "powered, no force"),
    (0x02, 0, "disable/clear/width, force 0",
     "the clear bit on its own"),
]

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)


def show(gripper, label):
    """Print the decoded gripper feedback, or report its absence."""
    gs = gripper.get_gripper_status()
    if gs is None:
        print(f"   {label}: no feedback")
        return None
    f = gs.msg.foc_status
    print(f"   {label}: {gs.msg.value:+.4f} m  mode={gs.msg.mode}  "
          f"zeroed={f.homing_status}  enabled={f.driver_enable_status}  "
          f"error={f.driver_error_status}")
    return gs


def is_zeroed(gripper):
    """True if the gripper currently reports homing_status."""
    gs = gripper.get_gripper_status()
    return gs is not None and gs.msg.foc_status.homing_status


def wait_zeroed(gripper, seconds=FLAG_WAIT):
    """Poll homing_status until it goes True, or `seconds` elapses."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if is_zeroed(gripper):
            return True
        time.sleep(0.1)
    return False


def acked(gripper):
    """True if a 0x476 response carrying instruction index 0x75 has arrived.

    The ACK is not what decides success - gripper_calibrate.py established that
    it can be absent while the zero still takes - but which variants ACK and
    which stay silent is worth recording, so this reaches into the driver's
    private response cache to find out. Wrapped because it is private: a bad
    guess about SDK internals should not take the run down.
    """
    try:
        return gripper._is_resp_set_instruction(0x75)
    except Exception:                             # noqa: BLE001 - diagnostic
        return None


def clear_ack(gripper):
    """Drop any cached ACK so the next one cannot be read as this attempt's."""
    try:
        gripper._clear_resp_set_instruction()
    except Exception:                             # noqa: BLE001 - diagnostic
        pass


def send_zero(gripper, status_code, force_mn):
    """Send set_zero = 0xAE carrying `status_code` and `force_mn` in the frame.

    force is a RAW integer in mN here, not newtons - the message class takes
    the wire units, which is why move_gripper_m() multiplies by 1e3 before
    constructing one. 1000 is the 1 N that AgileX's demo sends.
    """
    gripper._send_msg(ArmMsgGripperCtrl(
        status_code=status_code, force=force_mn, set_zero=0xAE))


def close_jaws(gripper):
    """Command the jaws shut and report where they ended up.

    The zero is taken wherever the jaws are, so they have to be at the stop
    first. Commanding 0.0 m targets the *existing* zero, which is already the
    hand-closed position from the last calibration, so this lands in the same
    physical place to within a few tenths of a millimetre.
    """
    gripper.move_gripper_m(0.0, force=CLOSE_FORCE_N)
    time.sleep(SETTLE)
    gs = gripper.get_gripper_status()
    if gs is None:
        return None
    print(f"    jaws at {gs.msg.value:+.4f} m")
    if gs.msg.foc_status.driver_error_status:
        print("    Driver is in error after closing - stopping before zeroing.")
        return None
    return gs


def die(message):
    """Stop with a message that lands before the disconnect line."""
    print(message)
    raise SystemExit(1)


robot.connect()

try:
    # Follower mode is what makes the arm push feedback, and every check below
    # is a feedback read. Leader mode is never entered, so the 0x159 teaching
    # broadcast that drives the jaws in backdrive.py never starts here.
    robot.set_follower_mode()
    time.sleep(1.0)

    gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
    time.sleep(1.5)

    gs = show(gripper, "before")
    if gs is None:
        die("No gripper feedback (0x2A8). Nothing to work with - check the "
            "CAN + XT30 lead into the forearm port, then run gripper_check.py.")

    if gs.msg.foc_status.homing_status:
        print("\n   homing_status is already True. Nothing to fix here -")
        print("   whatever set it, the flag is up. Stopping.")
        raise SystemExit(0)

    if gs.msg.mode == "angle":
        die("   The gripper is in ANGLE mode. Every variant below is a "
            "width-mode code; run gripper_calibrate.py first to put it back "
            "into width mode, then re-run this.")

    param = gripper.get_gripper_teaching_pendant_param(timeout=2.0)
    if param is None:
        print("\n   Stroke: no reply. Continuing anyway - the zero is taken "
              "where the jaws are, so it does not depend on the stroke.")
    else:
        print(f"\n   Stroke reads {param.msg.max_range_config:.3f} m")
        if not param.msg.max_range_config:
            die("   Stroke is 0 m, so a width command in metres has nothing "
                "to scale against and the jaws will not close on command. "
                "Set it with gripper_calibrate.py first.")

    print("\nTHE JAWS WILL CLOSE. The arm stays where it is - its motors are")
    print("never enabled here. Keep fingers out of the gripper.")
    input("Clear? Press Enter (Ctrl+C to abort): ")

    worked = []
    for status_code, force_mn, name, why in VARIANTS:
        print(f"\n[0x{status_code:02X} f={force_mn}] {name} - {why}")

        # Re-close before every attempt. A zero that lands rebases the
        # coordinate, so each variant has to start from the stop again. Note
        # that closing by command leaves the driver enabled - move_gripper_m()
        # carries the enable bit - so the 0x00 baseline here disables and zeroes
        # in one frame, where gripper_calibrate.py disables first and zeroes
        # after. The frame that carries the zero is identical either way.
        print("    closing the jaws ...")
        if close_jaws(gripper) is None:
            print("    Could not get the jaws closed. Skipping this variant.")
            continue

        clear_ack(gripper)
        send_zero(gripper, status_code, force_mn)
        latched = wait_zeroed(gripper)
        ack = acked(gripper)

        ack_text = {True: "ACK", False: "no ACK", None: "ACK unreadable"}[ack]
        if latched:
            print(f"    homing_status went TRUE  ({ack_text})")
            worked.append((status_code, force_mn, name))
            break
        print(f"    still False after {FLAG_WAIT:.1f} s  ({ack_text})")

    print()
    show(gripper, "final")
    print()

    if worked:
        status_code, force_mn, name = worked[0]
        print(f"SOLVED: status_code 0x{status_code:02X} with force {force_mn} mN "
              f"({name}) sets the flag.")
        print()
        print("The gripper is zeroed and now says so, which is what shake.py")
        print("checks, and what left the powered-gripper drag test inconclusive.")
        if status_code != 0x00 or force_mn != 0:
            print()
            print("Worth folding into gripper_calibrate.py: calibrate_gripper()")
            print("hardcodes status_code 0x00 with force 0, so it will keep")
            print("producing a zero without a flag until it sends this instead.")
    else:
        print("None of the width-mode codes set the flag, force or no force.")
        print()
        print("The zero itself still takes - the jaws close to ~0.000 m and")
        print("track commanded widths - so this is the flag alone refusing to")
        print("latch over CAN.")
        print()
        print("Not the web UI either: the NERO manual's 'Set Zero Point' is the")
        print("ARM JOINTS, and it documents no gripper zeroing at all. There is")
        print("no button being missed. AgileX's own protocol doc defines the")
        print("flag as 'False: Not zeroed, True: Zeroed or previously zeroed'")
        print("and 0xAE as the only way to set it, which is what was just sent")
        print("six ways. So either this gripper's firmware does not implement")
        print("the flag, or it wants something not in the published protocol.")
        print()
        print("Treat the flag as unreliable rather than the zero as missing:")
        print("the jaws demonstrably track commanded widths, which is the thing")
        print("shake.py actually needs. Ask AgileX support whether NERO grippers")
        print("set homing_status at all on firmware 1.20.")

except KeyboardInterrupt:
    print("\nAborted.")

finally:
    # Leave the jaws limp. The arm's motors were never enabled, so there is
    # nothing holding to take away, and a disabled gripper is the state
    # gripper_calibrate.py starts from - nothing here is holding a workpiece.
    try:
        gripper.disable_gripper()
    except Exception:                             # noqa: BLE001 - cleanup
        pass
    robot.disconnect()
    print("Disconnected.")
