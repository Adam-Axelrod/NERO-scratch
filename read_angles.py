"""Print the NERO's health flags and reported joint angles. Commands no motion.

For answering one question after something has gone wrong: does the arm's idea
of its pose match the pose it is physically in? Hold it somewhere unambiguous -
fully folded, or a link visibly straight - and compare. A constant per-joint
offset between what you see and what prints here means the joint zero references
have moved, not that anything downstream (teleop, the sim mapping) is wrong.

The health block above the angles is what to read first after the arm has fallen
or been dropped by a power cut. `angle_limit` names any joint the controller
believes is outside its soft limits, which is what a fall onto a hard stop looks
like; `collision` / `stall` / `driver_error` latch and stay latched until
`robot.reset()` or `clear_joint_error()`. A latched joint reports a pose that
need not be its real one, so read this before concluding the zeros have moved.

The motors are never enabled, so the arm holds nothing and nothing moves. If it
is already limp it will sag under its own weight; that is gravity, not this.

Run: .venv\Scripts\python.exe read_angles.py
"""

import argparse
import math
import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--seconds", type=float, default=0.0, help="Stop after N s. 0 runs until Ctrl-C.")
args = parser.parse_args()

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)
robot.connect()


def health() -> None:
    """One-shot dump of everything that latches after a fall."""
    status = robot.get_arm_status()
    if status is None:
        print("  no arm status frame - feedback is not flowing; run recover.py")
    else:
        msg = status.msg
        print(f"  arm_status={msg.arm_status}  ctrl_mode={msg.ctrl_mode}  teach_status={msg.teach_status}")
        err = msg.err_status
        limit = [i for i in range(1, 8) if getattr(err, f"joint_{i}_angle_limit", False)]
        comms = [i for i in range(1, 8) if getattr(err, f"communication_status_joint_{i}", False)]
        print(f"  angle_limit exceeded : {limit or 'none'}")
        print(f"  comms exception      : {comms or 'none'}")

    for i in range(1, 8):
        ds = robot.get_driver_states(i)
        if ds is None:
            print(f"  j{i}: no driver state")
            continue
        f = ds.msg.foc_status
        flags = [
            name
            for name, on in (
                ("collision", f.collision_status),
                ("stall", f.stall_status),
                ("driver_error", f.driver_error_status),
                ("overcurrent", f.driver_overcurrent),
                ("motor_hot", f.motor_overheating),
                ("driver_hot", f.driver_overheating),
                ("voltage_low", f.voltage_too_low),
            )
            if on
        ]
        enabled = "on" if f.driver_enable_status else "off"
        print(f"  j{i}: motor {enabled}  {' '.join(flags) if flags else 'clear'}")


try:
    fw = robot.get_firmware(timeout=5.0)
    if fw is None:
        raise SystemExit("No reply from arm - is it powered? Run probe_arm.py, then recover.py.")
    print("Connected. firmware:", fw["software_version"])

    # Feedback only flows while a session has asserted follower mode; this is
    # also what returns an arm left in leader mode by an earlier crash.
    robot.set_follower_mode()
    time.sleep(1.5)

    print("\nHealth:")
    health()

    print("\nHold the arm in a pose you can name, and compare. Ctrl-C to stop.\n")
    print("        " + "".join(f"     j{i}" for i in range(1, 8)) + "   feed")
    deadline = time.monotonic() + args.seconds if args.seconds else None
    last_stamp = None
    while deadline is None or time.monotonic() < deadline:
        reading = robot.get_leader_joint_angles() or robot.get_joint_angles()
        if reading is None:
            print("  (no joint feedback yet - if it was left dragging, run recover.py)")
        else:
            # Static angles alone prove nothing - an untouched arm and a frozen
            # cache look identical. The frame's own timestamp is what separates
            # them: it advances only when a new CAN frame has actually landed.
            fresh = last_stamp is None or reading.timestamp != last_stamp
            last_stamp = reading.timestamp
            print(
                "  deg   "
                + "".join(f"{math.degrees(a):+7.1f}" for a in reading.msg)
                + f"   {reading.hz:5.1f}Hz {'live' if fresh else 'STALE'}"
            )
        time.sleep(0.2)
except KeyboardInterrupt:
    print("\nstopping")
finally:
    robot.disconnect()
