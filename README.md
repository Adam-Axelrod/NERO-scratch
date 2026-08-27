# NERO arm — pyAgxArm quick reference

Scratch workspace for driving the AgileX NERO 7-DoF arm over CAN from Windows.

The SDK is `pyAgxArm` 1.0.0, installed in `.venv/`. The bundled demo at
`.venv/Lib/site-packages/pyAgxArm/demos/nero/test1.py` is a commented tour of the
whole API and is worth reading in full — most of what follows is distilled from it
and from the NERO driver source.

## Setup

Windows uses the `agx_cando` python-can interface on channel `"0"` at 1 Mbit/s.

```python
from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW

cfg = create_agx_arm_config(
    robot=ArmModel.NERO,
    firmeware_version=NeroFW.V120,   # note the SDK's spelling of "firmeware"
    interface="agx_cando",
    channel="0",
)
robot = AgxArmFactory.create_arm(cfg)
```

Pick the firmware constant to match what the arm reports from `get_firmware()`:

| Constant | Firmware range |
|---|---|
| `NeroFW.DEFAULT` | <= 1.10 |
| `NeroFW.V111` | 1.11 |
| `NeroFW.V112` | 1.12 |
| `NeroFW.V120` | >= 1.20 |

`probe_arm.py` in this directory sends a firmware request and prints which constant
to use.

## Lifecycle

```python
robot.connect()              # starts the CAN read thread
robot.is_connected()
robot.is_ok()                # comms healthy?
robot.get_fps()              # feedback rate — good liveness check
robot.disconnect()

while not robot.enable():    # enable() returns bool, not fire-and-forget
    time.sleep(0.01)
robot.disable()
```

`enable()` / `disable()` take `joint_index` 1–7; the default `255` means all joints.
`enable()` can legitimately return `False` on the first call, so always loop on it
before commanding motion.

## Stop and recover

```python
robot.electronic_emergency_stop()   # damped stop, all joints
robot.reset()                       # clears the stop / resets motion state
robot.clear_joint_error(1)
```

**This is the only stop available.** It is a CAN message, so it depends on the link
being alive, and the arm has no holding brakes — cutting power drops the arm rather
than stopping it. The arm stays latched after a stop until `reset()` is sent, so keep
that reachable in any script that can trigger one.

## Motion

| Command | Space | Args |
|---|---|---|
| `robot.move_j(joints)` | joint | 7 floats, rad |
| `robot.move_p(pose)` | Cartesian, point-to-point | `[x, y, z, roll, pitch, yaw]` (m, rad) |
| `robot.move_l(pose)` | Cartesian, straight line | same |
| `robot.move_c(start, mid, end)` | Cartesian arc | three poses |
| `robot.move_js(joints)` | joint, MIT-backed | 7 floats |
| `robot.move_mit(joint_index, p_des, v_des, kp, kd, t_ff)` | single joint impedance | see below |

The `move_*` calls set the motion mode for you, so `set_motion_mode()` is rarely
needed explicitly.

```python
robot.set_speed_percent(50)   # int 0-100 — keep this low while testing
```

MIT mode computes `T_ref = kp*(p_des - p) + kd*(v_des - v) + t_ff`.

- `p_des` ±12.5 rad, `v_des` ±45 rad/s
- `kp` 0–500, `kd` −5–5
- `t_ff` ±24 N·m (J1–2), ±16 (J3–4), ±8 (J5–7)
- `kp=kd=0` with a `t_ff` gives pure torque control

## Waiting for motion

There is no blocking move — poll `motion_status`:

```python
def wait_motion_done(robot, timeout=5.0, poll_interval=0.1):
    time.sleep(0.5)   # motion_status does not leave 0 instantly
    start = time.monotonic()
    while True:
        status = robot.get_arm_status()
        if status is not None and getattr(status.msg, "motion_status", None) == 0:
            return True
        if time.monotonic() - start > timeout:
            return False
        time.sleep(poll_interval)
```

## Reading state

```python
robot.get_joint_angles()     # .msg = list[float] rad, plus .hz / .timestamp
robot.get_flange_pose()
robot.get_tcp_pose()
robot.get_arm_status()
robot.get_motor_states(i)    # .msg.torque etc., i = 1..7
robot.get_driver_states(i)
robot.get_joints_enable_status_list()
robot.get_firmware()
robot.fk([0.0] * robot.joint_nums)
```

Every getter can return `None`, so None-check before touching `.msg`. Use
`robot.joint_nums` (7) rather than hardcoding the count.

**The arm only pushes feedback while a session has asserted follower mode.** After
a script disconnects it goes quiet, so a passive `can.Bus` listener run on its own
sees a completely silent bus even when everything is healthy — `check_can.py` will
report "NO traffic at all" on a perfectly good arm. Diagnose feedback from inside a
live session (`connect()` → `set_follower_mode()` → read), and treat a silent
passive listen as "nobody asked it to talk" rather than "the arm is dead".
`probe_arm.py` is the exception that still works while quiet: a firmware request is
a request/response exchange, which does not need active reporting at all.

So the two states are told apart like this:

| `probe_arm.py` | `check_can.py` | Meaning |
|---|---|---|
| replies | silent | Normal when idle. Assert follower mode to get feedback. |
| no reply | silent | Genuinely dead: unpowered, or leader mode with reporting off. |

## Limits and safety config

```python
robot.set_joint_limits_enabled(True)
robot.set_joint_angle_vel_limits(joint_index=1, max_joint_spd=3.14)
robot.set_joint_acc_limits(max_joint_acc=5.0)
robot.set_flange_vel_acc_limits(1.0, 0.06, 1.5, 0.4)
robot.set_crash_protection_rating(joint_index=1, rating=1)   # joint must be disabled
robot.set_tcp_offset([0, 0, 0.1, 0, 0, 0])
```

Preset software joint limits (rad), from `pyAgxArm/api/constants.py`:

| Joint | Min | Max |
|---|---|---|
| 1 | −2.705 | 2.705 |
| 2 | −1.745 | 1.745 |
| 3 | −2.758 | 2.758 |
| 4 | −1.012 | 2.147 |
| 5 | −2.758 | 2.758 |
| 6 | −0.733 | 0.960 |
| 7 | −1.571 | 1.571 |

Joints 4 and 6 are asymmetric, which is easy to trip over when writing something
like `[0.5] * 7`.

## Gripper

```python
eff = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
eff.move_gripper_m(0.07)     # metres
eff.move_gripper_deg(0)
eff.get_gripper_status()
```

Calibration: disable the gripper, set `max_range_config` via
`set_gripper_teaching_pendant_param()`, manually squeeze it closed, then call
`calibrate_gripper()`.

The gripper takes commands on `0x159`, but `0x2A8` is **not** its report —
measured on firmware 1.20, `0x2A8` keeps arriving with the gripper physically
unplugged, because it sits in the controller's feedback block next to the joints
(`0x2A5`/`0x2A6`/`0x2A7`, and `0x2A9` for j7). It is the controller's idea of the
gripper, and it survives the gripper's absence.

Nothing in the Python API fails loudly when the gripper is missing.
`init_effector()` succeeds with none fitted, `move_gripper_m()` posts a frame and
returns `None`, and `get_gripper_status()` returns a plausible width regardless —
so **there is no software liveness check for the gripper**. Look at the port.

One thing silently breaks position commands even when `0x2A8` is arriving:

- `max_range_config == 0` — no stroke configured, so a width in metres has nothing
  to scale against. It must be `0.07` or `0.1`.

`foc_status.homing_status` looks like a second one and is not. On this arm
(firmware 1.20) it reads `False` permanently and **gates nothing**. Every width-mode
zeroing variant — all four status codes, with and without the 1 N force AgileX's own
demo sends — left it `False` and drew no ACK, while the jaws zeroed to `+0.0000 m`
and tracked commanded widths to better than half a millimetre throughout.
`gripper_zero_flag.py` has the runs; `gripper_calibrate.py` sets a working zero but
cannot set the bit. Judge the zero by whether the jaws go where they are told.

There is no gripper zeroing in the web UI to fall back on — the manual's "Set Zero
Point" is the **arm joints**, and it documents no gripper procedure at all. `0xAE`
on `0x159` is the only documented mechanism, which is what `calibrate_gripper()`
already sends.

The gripper is powered from the forearm XT30 + CAN port; its own motor has two
such ports so it can be daisy-chained. With that lead unplugged the gripper is
invisible on the bus and back-drivable by hand. Once plugged in, `driver_enable_status`
goes `True` and it holds position — **losing the ability to backdrive the jaws is the
sign the connection is right**, not a fault.

`move_gripper_m()` sends status code `0x01` (enable + width mode) and
`move_gripper_deg()` sends `0x05` (enable + angle mode), so the command itself
enables the gripper and picks the mode — a gripper sitting in angle mode will
switch to width on the first `move_gripper_m()`.

`get_gripper_status()` returns the parser's **cached** frame, so once one has
arrived it never returns `None` again and a frozen reading is indistinguishable from
a live one. This matters in leader mode, which turns CAN active reporting off and
stops `0x2A8` along with the rest: the reading freezes at whatever it held when drag
started, then refills correctly on the next run — which is exactly what makes the
stale number look plausible rather than obviously broken.

**During drag, read `get_gripper_ctrl_states()` (`0x159`) instead.** It keeps
arriving in leader mode and its value tracks the jaws — move them by hand and it
follows. `backdrive.py` switches to it on entering drag and back to `0x2A8` outside.
There is no way to re-enable `0x2A8` for the duration: `set_normal_mode()` is a no-op
on >= 1.12 and the driver exposes no other feedback-enable call.

Mind the scaling on `0x159`. The decoder multiplies the raw count by `1e-6`
unconditionally, but the encoding follows the mode its `status_code` names — width
(`1`) is `1e6` counts per metre and decodes straight to metres, while angle (`5`) is
`1e3` counts per degree and so decodes **1000x too small**.

`gripper_check.py` checks all of the above.

## Teleop and drag modes

```python
robot.set_leader_mode()      # zero-force drag mode, CAN active reporting OFF
robot.set_follower_mode()    # normal controlled mode; power-up default
robot.get_leader_joint_angles()
```

**`set_normal_mode()` is a no-op on firmware >= 1.12** and warns when called. On
1.12 and later only leader and follower modes exist (aligned with Piper), and the
arm powers up in follower mode with CAN push already on — there is no manual
CAN-push setup to do. Use `set_follower_mode()` wherever older examples say
`set_normal_mode()`.

This matters because the version-specific driver overrides differ from
`drivers/nero/default/driver.py`. With `NeroFW.V120` the factory returns the
v120 driver, which inherits v112's overrides — read
`drivers/nero/versions/v112/driver.py` for the behaviour that actually applies.

`set_leader_mode()` is the backdrive / drag mode: motors stay enabled and hold
the arm against gravity while offering no resistance to being pushed.

**Send the gripper limp before entering drag.** A powered gripper thrashes in leader
mode, and it takes three things at once: it is **powered**, it is in **leader mode**,
and its jaws are **disturbed**. Remove any one and it stays quiet — powered jaws sat
still for 19 s undisturbed, limp jaws for 50 s, and back-driving a powered gripper in
*follower* mode just springs it back and settles. Only the first is under software
control, and you will have both hands on the arm, so bumping the jaws is not
something to rely on avoiding. `backdrive.py` calls `disable_gripper()` first; limp
jaws still report position on `0x159`, so nothing is lost by it.

The mechanism, inferred from the follower-versus-leader difference rather than proven
outright: leader mode republishes the gripper's measured position on `0x159`, which
is the gripper's own command ID, closing a laggy positive-feedback loop. At rest the
command equals the measurement, error is zero, and `0x159` sits frozen — hence the
quiet undisturbed runs. Disturb the jaws and the error comes back as a command to
chase. `probe_leader_gripper.py` has the controls for each condition.

**Leaving drag mode requires `set_follower_mode()`.** Leader mode sets
`enable_can_push = DISABLE`, so while dragging, `get_joint_angles()` goes stale
and live values arrive via `get_leader_joint_angles()`. If you exit with
`set_normal_mode()`, nothing happens — the arm stays in leader mode with
reporting off and stops answering entirely, which looks exactly like a dead bus.
`recover.py` gets it back.

`enable()` on >= 1.12 re-asserts CAN control mode and toggles CAN push back on as
a side effect, which is the SDK's own escape route from that state.

The Piper driver has a `restore_leader_drag_mode()`; the NERO driver does not, so
re-entering drag after leaving it means calling `set_leader_mode()` again.

## Drag teaching (record and replay)

The firmware supports kinesthetic teaching — `get_arm_status()` reports a
`teach_status` field with states for *start teaching record* (enter drag
teaching), *end teaching record*, *execute teaching trajectory*, pause, continue,
terminate, and *move to trajectory starting point*, alongside a `trajectory_num`
point counter and a `ctrl_mode` of 2 (Teaching mode) / 6 (Linkage teaching input).

**This SDK can only read those states, not command them.** There is no
`set_teach_status()` or equivalent on the NERO driver, so record and replay have
to be triggered from the web UI or pendant. What Python gives you is observation:
poll `get_arm_status()` to see which teaching state the arm is in.

The DIY equivalent using only this SDK is `backdrive.py` plus your own logging —
drag the arm, sample `get_leader_joint_angles()` into a list, then feed those
poses back through `move_j` (that is what `wave.py` plays).

## Scripts in this directory

Run with `.venv\Scripts\python.exe <script>`. The first three never enable the
motors, so nothing moves.

| File | What it does |
|---|---|
| `check_can.py` | Opens the bus and listens for 3 s, tallying frames per CAN ID. Confirms the adapter. A silent result does **not** mean a dead arm — see the feedback note above — so follow it with `probe_arm.py` before concluding anything. |
| `probe_arm.py` | Raw transmit test, then a firmware request via the SDK — distinguishes a silent arm from a broken link, and tells you which `NeroFW` constant to use. |
| `enable_feedback.py` | Confirms joint feedback is streaming, and puts the arm back in follower mode. On firmware >= 1.12 CAN push is already on at power-up, so there is nothing to switch on. |
| `recover.py` | Gets the arm answering again after it was left in leader (drag) mode with CAN reporting off. Commands no motion. |
| `read_angles.py` | Prints the arm's health flags, then its joint angles in degrees, live. Read it after a fall or a power cut: it names any joint the controller thinks is outside its soft limits, any latched collision/stall/driver error, and lets you compare the reported pose against the pose the arm is visibly in. Never enables the motors; commands no motion. |
| `connect.py` | Minimal connect / enable / `move_j` example. **This one moves the arm.** |
| `gripper_check.py` | Diagnoses a gripper that will not move or will not report. Asserts follower mode, then decodes the status flags (zeroed, enabled, errors, width/angle mode) and the configured stroke, and names the fix for each. Never enables the motors; the optional jaw test is off by default. |
| `gripper_calibrate.py` | Zeroes the gripper: disables it so the jaws go limp, sets the stroke, zeros on a hand-closed position, then checks the jaws track a commanded width. **Moves the jaws** in the last step; never enables the arm. |
| `backdrive.py` | Puts the arm into zero-force drag mode so you can move it by hand, printing the 7 joint angles in degrees plus the gripper opening as a cross-check against the web UI. Motors stay enabled throughout — they are what holds the arm up. |
| `shake.py` | Shakes a person's hand: offers the open gripper, waits for a keypress, closes to a fixed opening, shakes, releases. Edit `OFFER` **in degrees** and `GRIP_OPENING_M` in metres. Defaults to `DRY_RUN = True`. **Moves the arm with a person in the gripper once `DRY_RUN = False`** — read the header first. |
| `park.py` | End-of-day shutdown: folds the arm to a low park pose, **disables the motors** and closes the session, then measures how far the arm sagged on letting go. The only script here that calls `disable()`. **Moves the arm, then leaves it limp** — read the header, and once it has settled it is safe to switch the supply off. |
| `wave.py` | Waypoint trajectory player. Edit `HOME` and `WAYPOINTS` at the top **in degrees**; everything else is wired up, including conversion to the radians `move_j` wants. Defaults to `DRY_RUN = True`, which prints and limit-checks the trajectory without moving. **Moves the arm once `DRY_RUN = False`.** |

Run the first four in that order when bringing the arm up cold.
