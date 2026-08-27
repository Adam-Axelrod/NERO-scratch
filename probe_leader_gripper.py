"""Record what the NERO controller broadcasts on 0x159 during drag mode.

0x159 is the ID the gripper takes its commands on, and in leader mode the
controller also transmits on it. This file reproduced the backdrive.py gripper
thrash and established what it takes: a POWERED gripper, in LEADER mode, whose
jaws are DISTURBED. Remove any one of those three and it does not happen.

Measured so far on firmware 1.20, all with the arm sitting UNTOUCHED:

  follower mode             0x159 decodes, but from a single frame timestamp
                            that never advances - the echo of this script's own
                            enable command sitting in the parser cache, not the
                            controller transmitting. Nothing incoming.
  leader, gripper OUT, 6 s  frozen. 119 frames, one value, 0.0 mm swing.
  leader, gripper IN, 2 s   frozen. 39 frames, one value, 0.0 mm. Jaws still.
  leader, gripper IN, 50 s  frozen. 986 frames, one value, 0.0 mm. Jaws still.
  leader, gripper IN and
    POWERED, 19 s           frozen. 369 frames, every timestamp distinct so the
                            feed was live, value steady at 0.0231 m to within
                            one raw count. JAWS DID NOT MOVE.
                            BUT zeroed was False for this run - see below.

So powering the jaws did not reproduce it, and that result stands.

It was briefly suspected of being confounded: the gripper reported
homing_status False for the whole run, and an un-homed driver was thought to
have no reference for a position command and so might decline to servo at all,
which would produce the same null. gripper_zero_flag.py settled it the other
way. Across six zeroing attempts, every one of them with homing_status False,
move_gripper_m(0.0) closed the jaws to +0.0000 m on command, and they had
already tracked 0.05 m to +0.0495 m in gripper_calibrate.py. This gripper
servos perfectly well un-homed, so the flag does not gate movement, and a
powered gripper that could move did not move.

REPRODUCED, with MOVE_THE_ARM True: dragging the arm around did nothing on its
own, and the jaws began thrashing the moment they were pulled open by hand at
the same time. So the missing ingredient was never power or arm motion alone -
it was a DISTURBANCE to a powered gripper.

gripper_thrash.py then ruled the gripper's own servo out. In follower mode, the
same powered gripper held mid-travel and back-driven both ways springs back and
settles - no oscillation. Whatever goes unstable needs leader mode.

That leaves one mechanism standing, and it is the one this file originally
proposed and could never demonstrate: in leader mode the controller republishes
the gripper's measured position on 0x159, which is the ID the gripper takes its
commands on. At rest, command equals measurement, error is zero, and nothing
moves - which is why 0x159 sits frozen and why every undisturbed run above came
back null. Disturb the jaws and that error is fed back to them as a command to
chase, with lag, which is a loop that oscillates.

Not confounded by arm motion: repeated with MOVE_THE_ARM False and the arm held
completely still, pulling the jaws thrashed them just the same. The arm being
dragged in the first reproduction was incidental.

What the flags are for now, re-running any of this:

  ENABLE_GRIPPER    False leaves the jaws limp - the quiet control.
  DISTURB_THE_JAWS  the variable that matters. True is the reproduction.
  MOVE_THE_ARM      shown not to matter; kept for re-checking that.

On reading the 0x159 trace: it carries the gripper's own measured position -
move the jaws by hand and the value follows them - so it swings whenever the
jaws move, whatever moved them. It records the oscillation; it is not evidence
of what drove it. The mechanism above is inferred from the follower-versus-
leader difference, not from the shape of the trace. Proving it outright would
mean telling controller-sent 0x159 frames from gripper-sent ones, and this SDK
cannot: both land in the same parser slot under the one ID.

0x2A8 is sampled alongside but is USELESS during drag. Leader mode turns active
CAN reporting off, and the getter returns its last decoded frame forever rather
than None, so every 0x2A8 field - value, and the foc_status flags with it -
freezes at whatever it read on entering drag. That includes driver_enable_status:
this script cannot see the gripper's enable state change during a drag, so the
enable state is captured once before drag, where it is real, and reported as
"at entry" rather than pretended to be live.

THE JAWS MAY THRASH, for as long as you leave it running. That is the
measurement. Ctrl+C stops sampling and still prints the summary, and drag mode
is left on the way out. KEEP FINGERS OUT OF THE GRIPPER while dragging.

THE ARM'S MOTORS ARE ENABLED AND STAY ENABLED. They have to be: leader mode is
zero-force drag, and the motors are what hold the arm against gravity. It has
no holding brakes. Nothing commands the arm to move, but it is live throughout
- keep the workspace clear and do not cut power to stop it.

Run: .venv\\Scripts\\python.exe probe_leader_gripper.py
"""

import time

from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

# Set True to measure with the gripper deliberately plugged in, expecting the
# jaws to thrash. It only changes the warnings - the sampling is the same either
# way, and both cases want a long window now that a short one has been shown to
# miss the fault entirely.
EXPECT_THRASH = True

# Whether to ask for the arm to be dragged by hand during the leader-mode
# sample. 0x159 tracks the gripper rather than the arm, so there is no obvious
# path by which arm pose reaches the jaws - but the one reproduction so far had
# the arm moving AND the jaws being pulled at the same time, so the two are
# still confounded. Set this False and DISTURB_THE_JAWS True to separate them.
MOVE_THE_ARM = False

# Whether to ask for the jaws to be back-driven by hand during the leader-mode
# sample. THIS IS THE VARIABLE THAT REPRODUCES THE THRASH, and it is the one no
# probe run had until now: every earlier instruction here was "do not touch".
#
# gripper_thrash.py established that back-driving a powered gripper in FOLLOWER
# mode is stable - pushed or pulled, mid-travel, it springs back and settles.
# So if disturbing the jaws thrashes here with the arm held still, leader mode
# is the difference and the loop runs through the controller: it republishes
# the gripper's measured position on 0x159, which is the gripper's own command
# ID, so a disturbance is fed back to the jaws as a command to chase.
#
# Back-drive with a rigid object, not fingers. Thrashing jaws close as fast as
# they open.
DISTURB_THE_JAWS = True

# Power the gripper before entering drag mode. This is the variable under test:
# everything measured before was done with limp jaws, which report 0x159 happily
# and cannot act on it, so nothing ever reproduced.
#
# The enable is sent as a move command to the position the gripper already
# reports, so it powers up without being asked to go anywhere and any movement
# afterwards is not something this script asked for. The command has to match
# the gripper's mode: move_gripper_m() takes metres, move_gripper_deg() takes
# degrees, and the reported value is in whichever unit the mode says. Sending
# an angle reading to move_gripper_m() would read e.g. 30 deg as 30 METRES and
# drive the jaws to the end of their travel - so the mode is checked first.
ENABLE_GRIPPER = True

# Joint travel below this is treated as "the arm was not really moved", and the
# summary says so instead of reporting a clean result from a run that did not
# test anything. Degrees, on the joint that moved most.
MIN_TRAVEL_DEG = 5.0

SAMPLE_HZ = 20.0        # fast enough to see an alternation, not just a range
BASELINE_SECONDS = 2.0  # follower mode, before drag, for comparison

# Drag mode runs until Ctrl+C, or this many seconds, whichever comes first. The
# cap is a backstop against walking away from a live arm, not a sample length -
# stop it by hand as soon as you have seen what the jaws do.
DRAG_SECONDS_MAX = 60.0

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)

# Set once from the gripper's reported mode, before any sampling starts.
#
# 0x159's decoder multiplies the raw count by 1e-6 unconditionally, but the
# encoding depends on the mode: width is 1e6 counts per metre, so it decodes
# straight to metres, while angle is 1e3 counts per degree, so it decodes a
# thousand times too small. Everything below keeps the raw decode and converts
# only at print time, so the thresholds stay in one unit system.
ANGLE_MODE = False
VAL_SCALE = 1.0     # raw -> display value
VAL_UNIT = "m"
SWING_UNIT = "mm"   # swings are always shown as raw * 1000

# Gripper enable state read in follower mode, before drag, where 0x2A8 is real.
# Not re-read during drag: it freezes there, so a "live" reading is the value
# from this moment replayed back.
enabled_at_entry = None


def set_gripper_units(mode):
    """Fix the display units from the gripper's control mode."""
    global ANGLE_MODE, VAL_SCALE, VAL_UNIT, SWING_UNIT
    ANGLE_MODE = mode == "angle"
    VAL_SCALE = 1e3 if ANGLE_MODE else 1.0
    VAL_UNIT = "deg" if ANGLE_MODE else "m"
    SWING_UNIT = "deg" if ANGLE_MODE else "mm"


def read_angles():
    """Current joint angles in radians, or None.

    Leader mode turns normal CAN reporting off, so the live values arrive on the
    leader joint messages while get_joint_angles() goes stale - same fallback
    backdrive.py uses.

    The list is copied because the SDK hands back the same one every call and
    mutates it in place. Storing it uncopied makes every row point at the final
    pose, so a 26 deg drag records as 0.0 deg travel and the run silently looks
    like an arm nobody touched - exactly the false negative this is here to
    prevent.
    """
    leader = robot.get_leader_joint_angles()
    if leader is not None:
        return list(leader.msg)
    normal = robot.get_joint_angles()
    if normal is not None:
        return list(normal.msg)
    return None


def travel_deg(rows):
    """Degrees moved by whichever joint moved most across `rows`."""
    poses = [r["angles"] for r in rows if r["angles"]]
    if len(poses) < 2:
        return 0.0
    joints = min(len(p) for p in poses)
    return max(
        (max(p[j] for p in poses) - min(p[j] for p in poses)) * 57.29577951308232
        for j in range(joints)
    )


def sample(gripper, seconds, label, live=False):
    """Collect rows of {t, ctrl, ctrl_stamp, status, status_stamp, angles}.

    With `live`, prints a running readout so the trace can be watched against
    what the jaws are physically doing, and Ctrl+C stops sampling without
    abandoning the summary - the numbers from the moment the jaws started moving
    are the whole point of the run.
    """
    rows = []
    period = 1.0 / SAMPLE_HZ
    start = time.monotonic()
    try:
        while time.monotonic() - start < seconds:
            gcs = gripper.get_gripper_ctrl_states()
            gs = gripper.get_gripper_status()
            now = time.monotonic() - start
            rows.append({
                "t": now,
                "ctrl": None if gcs is None else gcs.msg.value,
                "ctrl_stamp": None if gcs is None else gcs.timestamp,
                "status": None if gs is None else gs.msg.value,
                "status_stamp": None if gs is None else gs.timestamp,
                "enabled": None if gs is None else gs.msg.foc_status.driver_enable_status,
                "zeroed": None if gs is None else gs.msg.foc_status.homing_status,
                "angles": read_angles(),
            })
            if live:
                print("   " + live_line(rows, now).ljust(100), end="\r")
            time.sleep(period)
    except KeyboardInterrupt:
        print()
        print("   stopped by Ctrl+C.")

    if rows:
        print(f"   {label}: {len(rows)} samples over {rows[-1]['t']:.0f} s, "
              f"arm moved {travel_deg(rows):.1f} deg")
    else:
        print(f"   {label}: no samples")
    return rows


def live_line(rows, now):
    """One-line running summary of the 0x159 stream, for the live readout.

    Deliberately does not show the gripper's enable bit. That comes from 0x2A8,
    which freezes on entering drag, so displaying it here would just replay the
    pre-drag value once a second and look like a live confirmation that the
    jaws are powered. The state at entry is printed once, before sampling.
    """
    ctrl = [r["ctrl"] for r in rows if r["ctrl"] is not None]
    moved = f"arm {travel_deg(rows):5.1f} deg"
    if not ctrl:
        return f"{now:5.1f}s  {moved}  0x159 -- (nothing transmitted yet)"
    swing = (max(ctrl) - min(ctrl)) * 1000
    distinct = len(set(round(v, 6) for v in ctrl))
    verdict = "SWINGING" if swing > 1.0 else "frozen"
    # 3 dp because one raw count is 0.001 in these units, and a stationary
    # reading dithers by a count or two - at 1 dp that shows as 0.0 next to a
    # distinct-value count of 2, which reads as a contradiction.
    return (f"{now:5.1f}s  {moved}  0x159 {ctrl[-1] * VAL_SCALE:+.4f} {VAL_UNIT}  "
            f"frames {len(ctrl)}  distinct {distinct}  "
            f"swing {swing:.3f} {SWING_UNIT}  {verdict}")


def summarise(rows, label, live_status):
    """Print the distinct values seen, in the order they appeared.

    `live_status` says whether 0x2A8 was actually being pushed during this
    sample. It is True in follower mode and False in leader mode, and it gates
    every 0x2A8-derived claim below - without it the frozen cache reads as a
    steady healthy signal, which is how "ENABLED throughout" got reported for
    runs where nothing was being measured at all.
    """
    print(f"\n--- {label} ---")

    ctrl = [r["ctrl"] for r in rows if r["ctrl"] is not None]
    status = [r["status"] for r in rows if r["status"] is not None]

    moved = travel_deg(rows)
    print(f"   arm:   moved {moved:.1f} deg (largest single joint)")

    # Whether the gripper was powered decides whether it could move at all. A
    # limp gripper reporting a frozen 0x159 says nothing about the fault, and
    # every run before this one was limp without anybody noticing.
    if not live_status:
        print(f"   grip:  enable state not observable here - 0x2A8 is frozen "
              f"in leader mode.\n"
              f"          At entry to drag it was enabled={enabled_at_entry}.")
    else:
        states = {r["enabled"] for r in rows if r["enabled"] is not None}
        zeroed = {r["zeroed"] for r in rows if r["zeroed"] is not None}
        if not states:
            print("   grip:  enable state unknown (no 0x2A8)")
        else:
            text = {frozenset([True]): "ENABLED - able to servo",
                    frozenset([False]): "limp - CANNOT move under power"}
            print("   grip:  " + text.get(frozenset(states),
                                          "enable state CHANGED during the run")
                  + f", zeroed={'/'.join(str(z) for z in sorted(zeroed))}")

    if not ctrl:
        print("   0x159: never decoded - nothing transmitted on it.")
    else:
        stamps = {r["ctrl_stamp"] for r in rows if r["ctrl_stamp"] is not None}
        print(f"   0x159: {len(ctrl)}/{len(rows)} samples decoded, "
              f"{len(stamps)} distinct frame timestamps")
        print(f"          range {min(ctrl) * VAL_SCALE:+.6f} .. "
              f"{max(ctrl) * VAL_SCALE:+.6f} {VAL_UNIT}  "
              f"(swing {(max(ctrl) - min(ctrl)) * 1000:.3f} {SWING_UNIT})")
        distinct = sorted(set(round(v, 6) for v in ctrl))
        if len(distinct) <= 8:
            # A short list is the interesting answer: it means the value is
            # switching between a few fixed points rather than sweeping.
            #
            # Printed to 6 dp because the distinctness test rounds to 1e-6 and
            # that is also one raw count, so neighbouring values differ in the
            # last place only - at 4 dp they print identically and the line
            # reads as "2 distinct values" followed by the same number twice.
            print(f"          only {len(distinct)} distinct values: "
                  + ", ".join(f"{v * VAL_SCALE:+.6f}" for v in distinct))
            if len(distinct) > 1 and (max(distinct) - min(distinct)) <= 2e-6:
                print("          (that is 1-2 raw counts - dither on a "
                      "stationary reading, not movement)")
        else:
            print(f"          {len(distinct)} distinct values (a sweep, "
                  f"not an alternation)")

    if not status:
        print("   0x2A8: never decoded - nothing transmitted on it.")
    else:
        stamps = {r["status_stamp"] for r in rows if r["status_stamp"] is not None}
        print(f"   0x2A8: {len(status)}/{len(rows)} samples decoded, "
              f"{len(stamps)} distinct frame timestamps")
        print(f"          range {min(status):+.4f} .. {max(status):+.4f} {VAL_UNIT}")
        if not live_status:
            print("          (frozen - one timestamp is the expected result "
                  "here, not a fault)")

    # On a long run the opening seconds are the least interesting part - what
    # matters is the moment 0x159 stops sitting still, so find it and print
    # either side of it. Falling back to the first rows when it never moves.
    start = 0
    heading = "first 30 samples"
    if ctrl:
        first = ctrl[0]
        for index, row in enumerate(rows):
            if row["ctrl"] is not None and abs(row["ctrl"] - first) > 0.0005:
                start = max(0, index - 10)
                heading = ("30 samples around the first move "
                           f"(t={row['t']:.2f}s)")
                break

    print(f"\n   {heading} (t, 0x159, 0x2A8) in {VAL_UNIT}:")
    for row in rows[start:start + 30]:
        cv = row["ctrl"]
        sv = row["status"]
        cv_text = "    --  " if cv is None else f"{cv * VAL_SCALE:+8.4f}"
        sv_text = "    --  " if sv is None else f"{sv:+8.4f}"
        print(f"     {row['t']:5.2f}s  {cv_text}  {sv_text}")


robot.connect()

entered_drag = False
try:
    fw = robot.get_firmware(timeout=5.0)
    if fw is None:
        raise SystemExit("No reply from arm - is it powered? Run probe_arm.py.")
    print("Connected. firmware:", fw["software_version"])

    print()
    print("This enters DRAG MODE. Confirm before continuing:")
    if ENABLE_GRIPPER:
        print("  - ENABLE_GRIPPER is set. The jaws are POWERED before drag and")
        print("    ARE EXPECTED TO RUN AWAY - that is what this run reproduces.")
        print("  - KEEP FINGERS OUT OF THE GRIPPER. Ctrl+C stops it.")
    elif EXPECT_THRASH:
        print("  - the gripper should be PLUGGED IN, but is left however it is.")
        print("    If it is limp it cannot chase anything and nothing will")
        print("    happen - set ENABLE_GRIPPER to actually reproduce the fault.")
    else:
        print("  - the gripper is UNPLUGGED from the forearm port")
    print("  - the workspace under the arm is clear")
    print("  - you can take hold of the arm if it needs supporting")
    input("All true? Press Enter (Ctrl+C to abort): ")

    gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
    time.sleep(1.5)

    # Motors first. Leader mode without them is not "free to move", it is
    # "falls over" - there are no holding brakes on this arm.
    deadline = time.monotonic() + 5.0
    while not robot.enable():
        if time.monotonic() > deadline:
            raise SystemExit("Motors did not enable within 5 s.")
        time.sleep(0.01)
    print("\nMotors enabled - the arm is holding itself.")

    gs = gripper.get_gripper_status()
    if gs is None:
        raise SystemExit("No 0x2A8 - the arm is not reporting. Run recover.py.")

    # Everything printed and commanded below depends on this: the reported
    # value is metres in width mode and degrees in angle mode, and the two take
    # different move commands.
    set_gripper_units(gs.msg.mode)
    print(f"Gripper is in {gs.msg.mode} mode, reads {gs.msg.value:+.4f} {VAL_UNIT}, "
          f"enabled={gs.msg.foc_status.driver_enable_status}, "
          f"zeroed={gs.msg.foc_status.homing_status}")

    if ENABLE_GRIPPER:
        # Power the jaws where they already are, so the enable itself asks for
        # no motion - the move command is what carries the enable bit and
        # brings the driver out of the limp state. Anything that moves after
        # this was not commanded by this script.
        #
        # The command must match the mode. move_gripper_m() reads its argument
        # as metres, so feeding it an angle-mode reading of 30 would command 30
        # metres and drive the jaws to the end of their travel - a commanded
        # move that would then be mistaken for the runaway being reproduced.
        print(f"\nPowering the gripper at its current position "
              f"({gs.msg.value:+.4f} {VAL_UNIT}) - KEEP CLEAR ...")
        if ANGLE_MODE:
            gripper.move_gripper_deg(round(gs.msg.value, 3), force=0.5)
        else:
            gripper.move_gripper_m(round(gs.msg.value, 4), force=0.5)
        time.sleep(1.5)
        gs = gripper.get_gripper_status()
        if gs is not None and not gs.msg.foc_status.driver_enable_status:
            print("   It did not take - still limp. The run will prove nothing;")
            print("   carrying on so the trace shows that rather than hiding it.")
        else:
            print("   Powered.")

    # Last look at 0x2A8 while it is still real. From set_leader_mode() onward
    # every field of it is a replay of this moment.
    gs = gripper.get_gripper_status()
    enabled_at_entry = None if gs is None else gs.msg.foc_status.driver_enable_status
    print(f"Gripper enable state at entry to drag: {enabled_at_entry}")

    print(f"\n[1] Baseline in follower mode ({BASELINE_SECONDS:.0f} s) ...")
    baseline = sample(gripper, BASELINE_SECONDS, "follower")

    print("\n[2] Entering drag mode. Sampling until Ctrl+C "
          f"(or {DRAG_SECONDS_MAX:.0f} s) ...")
    if MOVE_THE_ARM:
        print("    MOVE THE ARM BY HAND, the way you would in backdrive.py.")
        print("    The summary reports how far it actually moved and will say")
        print("    if that was too little to have tested anything.")
    else:
        print("    DO NOT TOUCH THE ARM. Holding it still is the point of this")
        print("    run - it is what separates arm motion from the jaws.")
    if DISTURB_THE_JAWS:
        print()
        print("    BACK-DRIVE THE JAWS - push and pull them against the servo,")
        print("    mid-travel, letting go partway. USE A RIGID OBJECT, NOT YOUR")
        print("    FINGERS: this is the condition that thrashes, and thrashing")
        print("    jaws close as fast as they open.")
    else:
        print("    Do not touch the jaws either.")
    print("    WATCH THE JAWS - whether they move is the measurement, and the")
    print("    line below only records it. Stop as soon as you have seen it.")
    print()
    robot.set_leader_mode()
    entered_drag = True
    drag = sample(gripper, DRAG_SECONDS_MAX, "leader", live=True)

    summarise(baseline, "FOLLOWER MODE (before drag)", live_status=True)
    summarise(drag, "LEADER MODE (during drag)", live_status=False)

    # From the pre-drag reading, not from the drag rows: 0x2A8 is frozen there,
    # so every drag row carries this same value and counting them would just be
    # this one measurement dressed up as hundreds.
    powered = bool(enabled_at_entry)
    print()
    if not powered:
        print("THIS RUN PROVES NOTHING ABOUT THRASHING: the gripper was limp on")
        print("entering drag. Limp jaws report 0x159 and cannot act on it, so a")
        print("frozen trace is the expected result. Every run before this one was")
        print("in exactly this state without it being noticed. Check the")
        print("'Powering the gripper' step above - if it said the enable did not")
        print("take, that is the thing to fix before this test means anything.")
    else:
        print("Gripper was POWERED on entering drag, so it was able to move.")
        print("The result is what YOUR EYES saw, not what the trace says:")
        print("  - jaws moved:     powering it is the trigger. Compare against a")
        print("                    run with ENABLE_GRIPPER = False, which should")
        print("                    sit still, to confirm that is the variable.")
        print("  - jaws sat still: powering it is not the trigger. The thrash")
        print("                    reported in backdrive.py needs another cause,")
        print("                    or does not reproduce on this firmware.")
    print()
    print("  On reading the 0x159 trace above: it carries the gripper's own")
    print("  measured position - move the jaws by hand and it follows them. So")
    print("  if the jaws moved it will have swung, whatever made them move, and")
    print("  a swing is NOT evidence that the broadcast is what drove them.")
    print("  What it does tell you is how far they went, and whether the value")
    print("  alternated between a few fixed points or swept through many.")
    print()
    print("  0x2A8 is frozen for the whole drag sample - leader mode stops")
    print("  active reporting and the getter replays its last frame - so the")
    print("  leader-mode 0x2A8 numbers describe the moment drag started only.")

except KeyboardInterrupt:
    print("\nAborted.")

finally:
    if entered_drag:
        # Follower is what leaves leader mode; set_normal_mode() is a no-op on
        # firmware >= 1.12 and would leave the arm silent (see recover.py).
        print("\nLeaving drag mode - keep hands clear.")
        robot.set_follower_mode()
        time.sleep(0.5)
        if robot.get_joint_angles() is None:
            print("WARNING: no joint feedback after leaving drag mode.")
            print("         Run recover.py before using the arm again.")
    # Deliberately not calling robot.disable(): with no holding brakes,
    # disabling the motors lets the arm fall under its own weight.
    robot.disconnect()
    print("Disconnected. Motors left enabled and holding.")
