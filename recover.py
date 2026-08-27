"""Get the NERO talking again after it was left in leader (drag) mode.

Leader mode turns CAN active reporting off. On firmware >= 1.12 the old
`set_normal_mode()` is a no-op, so a script that used it to leave drag mode
never actually left - the arm stays in leader mode with feedback switched off
and stops answering, which looks exactly like a dead bus.

This tries the two non-destructive fixes in order, then tells you what to do
if neither works. It does not command any motion.

Run: .venv\\Scripts\\python.exe recover.py
"""

import time
import warnings

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

# set_normal_mode() is not called here, but silence the compatibility warning
# in case anything underneath reaches for it.
warnings.filterwarnings("ignore", message=r".*set_normal_mode\(\) has no effect.*")

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)


def talking(timeout=3.0):
    """True if the arm answers a firmware request."""
    try:
        return robot.get_firmware(timeout=timeout) is not None
    except Exception as exc:                      # noqa: BLE001 - diagnostic
        print("    (firmware request raised:", exc, ")")
        return False


def feedback_live(seconds=2.0):
    """True if joint feedback is actually streaming."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if robot.get_joint_angles() is not None:
            return True
        time.sleep(0.05)
    return False


def recovered(seconds=2.0):
    """True only if the arm both answers AND pushes feedback.

    Answering is not enough. A direct request is a request/response exchange,
    which works with CAN active reporting switched off - so an arm stuck in
    that state replies to probe_arm.py while check_can.py sees a completely
    silent bus. Both halves have to be true before this is fixed.
    """
    return talking() and feedback_live(seconds)


robot.connect()

try:
    print("[1] Is the arm answering and pushing feedback?")
    if recovered():
        print("    Yes - nothing to recover.")
        raise SystemExit(0)

    if talking():
        # The state that looks like success and is not: the arm answers, so
        # the bus and the wiring are fine, but nothing is being pushed. It
        # needs the same repair as a fully silent arm.
        print("    Answers requests, but is NOT pushing feedback.")
        print("    CAN active reporting is off - same repair as a silent arm.")
    else:
        print("    No reply at all.")

    # Follower is the power-up default on firmware >= 1.12. Sending it needs
    # no reply from the arm, so it works even while it is silent.
    print("\n[2] Leaving leader mode (set_follower_mode) ...")
    robot.set_follower_mode()
    time.sleep(1.0)

    if recovered():
        print("    Feedback is back.")
    else:
        print("    Still not pushing.")

        # enable() on firmware >= 1.12 re-asserts CAN control mode and toggles
        # CAN push back on as a side effect - it is the SDK's own way out of
        # this state. It energises the motors but commands no motion.
        print("\n[3] Re-asserting CAN control mode (enable) ...")
        robot.enable()
        time.sleep(1.0)

        if recovered():
            print("    Feedback is back.")
        else:
            print("    Still not pushing after both attempts.\n")
            print("    Next step is a power cycle, and the arm has no")
            print("    holding brakes - cutting power WILL drop it.")
            print("    Before switching off:")
            print("      1. Take hold of the arm and support its weight.")
            print("      2. Lower it to a low, stable pose, or rest the")
            print("         forearm on the bench.")
            print("      3. Only then power off, wait, power on.")
            print("    Firmware >= 1.12 powers up in follower mode with")
            print("    CAN push already on, so a cycle clears this state.")
            raise SystemExit(1)

    print("\n[4] Checking joint feedback ...")
    angles = robot.get_joint_angles()
    print("    Pose (deg):", "  ".join(
        f"j{i}{a * 57.29577951308232:+8.2f}"
        for i, a in enumerate(angles.msg, start=1)
    ))
    print("\nRecovered. check_can.py and probe_arm.py should pass now.")

finally:
    # Deliberately not calling robot.disable(): with no holding brakes,
    # disabling the motors lets the arm fall under its own weight.
    robot.disconnect()
