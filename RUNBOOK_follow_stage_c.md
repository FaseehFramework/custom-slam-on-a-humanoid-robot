# Stage C: first follower-driven motion, step by step

**This is the first time the follower moves the robot.** Three short tests, each one only
after the previous one is clean and we have talked:

- **C1:** home -> waypoint `c1` (3.06 m, saved 2026-10-21). Tests the turn in place, the walk
  and the stop. **Follower v2 (2026-10-21):** turns in place at ~30-55 deg/s, walks at ~0.45 m/s
  (mc's slowest walk; the first try at "0.12 m/s" could not turn at all, see README "Stage C1").
- **C2:** c1 -> home, and the follower is **killed mid-walk on purpose**. Only mc's own
  timeout can stop the robot then. Tests the last untested backstop.
- **C3:** home -> office_door (5 m), the leg you walked straight in the shadow run.

**Your job in every test:** hold the controller, hands on the sticks.
- **Any stick input cancels the run immediately.** It then stays cancelled; it does not
  resume when you let go.
- **E-stop** if the robot does anything you don't like and the stick does not stop it.
- Keep the area of each leg clear of people, and keep away from the other robot and the sofas.

Run every command from the repo on the laptop. On the robot's AP, put `X2_HOST=soc1ap` in
front of each one.

---

## Before you start

- Robot on, torque on, standing. Controller connected.
- **The home tape.** The same tape as stage B.
- **Choose the c1 spot:** 1.5-2 m from home, **off to one side**, so the robot has to turn
  about 45-90 deg first. The floor in between and around it must be clear, with no threshold.
  Tape it like home: both feet + an arrow.

## 1. Start localisation and recording on the home mark

Robot on the home tape, still, facing the arrow.
```bash
./tools/live_slam.sh --start --record follow_c_01 --localize map01
./tools/live_slam.sh --status      # after ~15 s: LOCALISED, then TRACKING, and the recording
```
**Paste the status output to me.**

## 2. Save c1 (already done 2026-10-21: skip this step unless the c1 tape has moved)

Drive the robot onto the c1 tape and stand it still for 3 s:
```bash
./tools/follow.sh mark c1
```
Then drive back onto the home tape, aligned with the arrow, still.

## 3. Check the plan

```bash
./tools/follow.sh plan --from home c1
```
It should show one leg of 1.5-2 m with a turn first, and `preflight: OK`.
**Paste it to me and wait for my go-ahead.**

## 4. C1: home -> c1

Hands on the controller. Then:
```bash
./tools/follow.sh go --from home c1
```
Type `GO`, then hold the controller.

**What should happen:**
1. Within about a second, the robot starts stepping (mc switches to walking by itself).
2. It turns in place toward c1, briskly (about 30-55 deg/s, like your half stick), and stops
   turning a little early. It may still be up to ~15 deg off; it fixes that while walking.
3. It walks: up to speed in under a second, then your normal slow walk (~0.5 m/s). (Measured
   in C1-C3; the 3 s creep seen in the calibration was at smaller commands.)
4. **It stops close to c1: within ~0.2 m short of it, or slightly past.** Forward is cut
   0.35 m out and the robot coasts in.
5. It stands again after about 4 s. The terminal shows `ARRIVED`, `[result] COMPLETED` and
   `after the stop: stopped`.

**If it turns the wrong way, walks toward anything, or does not stop: flick a stick.** (A wrong
turn direction is caught by the follower too, but only after up to ~60 deg of rotation.)

**Then tell me:** where it stopped against the c1 tape (cm, per foot), and paste the terminal
output.

## 5. C2: c1 -> home with a deliberate crash

**Only after my go-ahead on C1.** Robot on the c1 tape or near it, still.

The leg first:
```bash
./tools/follow.sh plan --from c1 home
```
Then, in a **second terminal**, start the crash helper **first**:
```bash
./tools/follow.sh crash
```
It waits for the follower. Then, in the first terminal:
```bash
./tools/follow.sh go --from c1 home
```
Type `GO`, then hold the controller.

**What should happen:**
1. The robot turns toward home and starts walking.
2. 4 s into the walk (at walking speed), the crash helper kills the follower. The first
   terminal shows the connection end, with no `[result]`.
3. **The robot stops by itself within about 1.5 s** and stands again a few seconds later.
   (Done 2026-10-21: mc dropped the command 0.21 s after the kill; the robot was nearly still
   1.25 s after it and had travelled 0.37 m.)

**If it keeps walking more than ~2 s after the kill message: E-STOP.** Not just the stick:
if mc did not drop the dead follower's command, letting go of the stick could hand control
back to it.

**Tell me** whether and how quickly it stopped, and paste both terminals.

## 6. C3: home -> office_door

Only after my go-ahead. Drive the robot back onto the home tape, then:
```bash
./tools/follow.sh plan --from home office_door
./tools/follow.sh go --from home office_door
```

## 7. C4: two legs, home -> c1 -> office_door, then align at the door

**Done 2026-10-22, clean** (bag `follow_c_03`; README "Stage C with follower v2"). Added
2026-10-21 after C1-C3 were clean. Tests chaining two waypoints, a new 2.2 m leg
(c1 -> door; operator: clear and straight) and the first `--align-final`. It avoids the ~160
deg turn at the door until the drift after big turns (README "Stage C with follower v2") is
fixed.

1. Robot on the home tape, still, facing the arrow:
   ```bash
   ./tools/live_slam.sh --start --record follow_c_03 --localize map01
   ./tools/live_slam.sh --status      # after ~15 s: TRACKING, and the recording running
   ```
   **Paste the status to me.**
2. ```bash
   ./tools/follow.sh plan --from home c1 office_door
   ```
   Two legs, `preflight: OK`. **Paste it and wait for my go-ahead.**
3. Hands on the controller:
   ```bash
   ./tools/follow.sh go --from home c1 office_door --align-final
   ```

**What should happen:**
1. Leg 1 exactly as C1: turn ~49 deg left, walk, stop near the c1 tape.
2. **At c1 it stops and stands for ~2-5 s.** That pause is the follower measuring where it
   stopped, not a fault.
3. Leg 2: it turns right ~55-60 deg toward the door, stopping the turn ~20 deg early, and walks.
   It may wander up to ~0.4-0.6 m off the straight line in the first 2 s before the steering
   takes hold (seen in C2). **If it heads for the door frame or anything else: flick a stick.**
4. About 0.35 m before the door it stops walking and **turns left in place, ~40 deg**, toward
   the direction saved at the door (35 deg in the map). It will likely stop 10-25 deg short of
   it: the turn stops early by design.
5. `[result] COMPLETED`, two `ARRIVED` lines, `after the stop: stopped`.

**Then tell me** where it stopped at c1 (cm against the tape) and how it faced at the door,
and paste the terminal.

## 8. C5: round trip home -> c1 -> home, align on the home arrow

**Done 2026-10-23** (rerun `follow_c_06`: COMPLETED; home 0.30 m behind / 0.30 m left / ~15 deg
clockwise by tape, matching the map; README "Stage C with follower v2"). Added 2026-10-23
after C4. Tests the return leg with C2's big turn (completed this time, in
open space) and gives the first **physical** check of the stop and of the final align: the
home tape has an arrow.

**First attempt (follow_c_04) was interrupted by hand** when someone walked in front. If that
happens again: **flick a stick, do not pull the robot.** The follower cannot see hands; it kept
commanding the turn for 6 s while the robot was held. The stick stops the run at once.
Every new try needs a NEW recording name (`follow_c_04` and `follow_c_05` are taken).

1. Robot on the home tape, still, facing the arrow:
   ```bash
   ./tools/live_slam.sh --start --record follow_c_06 --localize map01
   ./tools/live_slam.sh --status      # after ~15 s: TRACKING, and the recording running
   ```
   **Paste the status to me.**
2. ```bash
   ./tools/follow.sh plan --from home c1 home
   ```
   Two legs, `preflight: OK`. **Paste it and wait for my go-ahead.**
3. Hands on the controller:
   ```bash
   ./tools/follow.sh go --from home c1 home --align-final
   ```

**What should happen:**
1. Leg 1 as C1/C4: turn ~50 deg left, walk, stop near the c1 tape, stand ~4 s.
2. **At c1 it turns about 170-180 deg in place.** Near 180 deg it may pick either direction;
   once it starts, it keeps that direction.
3. It walks back. **It may wander up to ~0.6 m off the line in the first 2 s** (C2). Open
   space, so that is expected; flick a stick only if it heads for something.
4. About 0.35 m before home it stops walking and **turns left in place, ~130 deg**, toward the
   arrow. Expect it to stop 10-25 deg short of the arrow (the turn stops early by design).
5. `[result] COMPLETED`, two `ARRIVED` lines, `after the stop: stopped`.

**Then, BEFORE you move the robot, measure at home:**
- each foot against its tape mark: cm forward/back and left/right;
- the angle between the robot's feet and the arrow, and which way (left/right of it).

Paste the terminal and the measurements to me.

## 9. C6: the C5 round trip again, follower v3 (approach point + later align cut-off)

**Run 2026-10-23 (`follow_c_07`): ABORTED at the approach point by the follower's pose-jump
stop.** The localizer's map heading drifted ~17 deg on the walk back past home, then snapped
back during the turn (README "C6"). Do not repeat this route until the localizer drift
facing back past home is understood. Added 2026-10-23. Same route as C5, so the tape numbers
compare directly: C5 ended 0.30 m
behind, 0.30 m left, ~15 deg clockwise. You confirmed the space 1 m behind the home tape is
clear.

1. Robot on the home tape, still, facing the arrow:
   ```bash
   ./tools/live_slam.sh --start --record follow_c_07 --localize map01
   ./tools/live_slam.sh --status      # after ~15 s: TRACKING, and the recording running
   ```
2. ```bash
   ./tools/follow.sh plan --from home c1 home --align-final
   ```
   Three legs: `c1`, `home-approach` (~3.9 m), `home` (1.00 m), then "arrives about in
   line". `preflight: OK`. **Paste it and wait for my go-ahead.**
3. Hands on the controller:
   ```bash
   ./tools/follow.sh go --from home c1 home --align-final
   ```

**What should happen:**
1. Leg 1 as before: to c1, stop, stand ~4 s.
2. Leg 2: it turns ~170 deg at c1 and walks back, **passing ~0.6 m beside the home tape (the
   tape on its left), to a point ~1 m behind the home tape.** It stops there and stands ~4 s. It may
   wander up to ~0.6 m off the line early in the leg.
3. Leg 3: it turns ~145 deg at that point, to face the arrow's direction, then walks ~1 m
   straight in and stops on or near the tape.
4. At most a small final turn. `[result] COMPLETED`, three `ARRIVED` lines.

**Then, BEFORE you move the robot, measure** as for C5: each foot against its tape mark (cm
forward/back, left/right) and the angle of the feet against the arrow (which side).

## 10. C7: home -> c1 with the approach point, facing into the office the whole way

Added 2026-10-23 after C6. Tests follower v3 (approach point + 15 deg align cut-off) where
localisation has been good, and gives the first tape check of both at the c1 arrow. Operator:
the space between home and c1 (more than 1 m short of the c1 tape) is clear.

1. Robot on the home tape, still, facing the arrow:
   ```bash
   ./tools/live_slam.sh --start --record follow_c_08 --localize map01
   ./tools/live_slam.sh --status      # after ~15 s: TRACKING, and the recording running
   ```
2. ```bash
   ./tools/follow.sh plan --from home c1 --align-final
   ```
   Two legs: `c1-approach` (~2.3 m), `c1` (1.00 m), then "arrives about in line".
   `preflight: OK`. **Paste it and wait for my go-ahead.**
3. Hands on the controller:
   ```bash
   ./tools/follow.sh go --from home c1 --align-final
   ```

**What should happen:**
1. It turns ~60 deg left and walks ~2.3 m to a point 1 m short of the c1 tape, on the home side.
   It stops and stands ~4 s.
2. It turns ~45 deg right, to face along the c1 arrow, then walks ~1 m straight onto the tape.
3. At most a small final turn. `[result] COMPLETED`, two `ARRIVED` lines.

**Then, BEFORE you move the robot, measure at c1:** each foot against its tape mark (cm
forward/back, left/right) and the angle of the feet against the c1 arrow (which side).

**Done 2026-10-23 (`follow_c_08`): COMPLETED.** c1 0.15 m and 9 deg off by the map; the c1 tape
was gone, so there was no tape check.

## 11. C8: a new taped waypoint t1, then home -> t1 with the approach, measured

**Done 2026-10-23 (`follow_c_09`): COMPLETED.** t1 0.14 m / 7 deg by the map; operator: "right on
spot ... exact". Added 2026-10-23. The first measured check of follower v3 against tape.

**Choosing t1 (operator):**
- Into the office (facing away from home), 2.5-4 m from home, on a clear floor.
- Its arrow pointing ~60-90 deg away from the direction home -> t1, so the approach point
  matters.
- **Clear floor 1 m behind t1 along its arrow** (the approach point), and between there and
  home.
- Tape both feet + an arrow, as for home.

1. Live SLAM running and TRACKING (start it on the home tape if it is not). Drive the robot onto
   the t1 tape, feet on the marks, facing the arrow, still for 3 s:
   ```bash
   ./tools/follow.sh mark t1
   ```
2. Drive back onto the home tape, facing the arrow. Restart with a recording:
   ```bash
   ./tools/live_slam.sh --stop
   ./tools/live_slam.sh --start --record follow_c_09 --localize map01
   ./tools/live_slam.sh --status
   ./tools/follow.sh plan --from home t1 --align-final
   ```
   **Paste the status and the plan, and wait for my go-ahead.**
3. Hands on the controller:
   ```bash
   ./tools/follow.sh go --from home t1 --align-final
   ```
4. **Before you move the robot:** each foot against its t1 tape mark (cm forward/back,
   left/right) and the angle of the feet against the t1 arrow (which side).

## 12. C9: C6 again (home -> c1 -> home, approach behind home), banner removed

**Done 2026-10-23 (`follow_c_10`): COMPLETED, "very good".** Feet 6-8 cm behind the home tape,
5-10 deg clockwise (C5 without the approach: 30 cm behind, 30 cm left, 15 deg). Added 2026-10-23.
C6 failed because a banner on the glass wall behind home was not in the map
(README "C6 cause"). It is gone now. This repeats C6 for the tape check at home. The space
1 m behind the home tape is clear (operator).

1. Robot on the home tape, still, facing the arrow. If live SLAM is still running from C8,
   stop it first:
   ```bash
   ./tools/live_slam.sh --stop
   ./tools/live_slam.sh --start --record follow_c_10 --localize map01
   ./tools/live_slam.sh --status
   ./tools/follow.sh plan --from home c1 home --align-final
   ```
   Three legs: `c1`, `home-approach` (~3.9 m), `home` (1.00 m). **Paste the status and the plan,
   and wait for my go-ahead.**
2. Hands on the controller:
   ```bash
   ./tools/follow.sh go --from home c1 home --align-final
   ```

**What should happen:** as C6, section 9. It goes to c1, turns ~170 deg, walks back passing
~0.6 m beside the home tape (tape on its left) to a point ~1 m behind it, stands, turns ~145 deg,
walks ~1 m onto the tape. At most a small final turn. If it stops with `pose jumped`, that is
the localisation guard again: paste it, nothing else is needed.

**Then, BEFORE you move the robot:** each foot against its home tape mark (cm forward/back,
left/right) and the angle of the feet against the arrow (which side).

## 13. Stop and collect

```bash
./record_walk.sh --fetch follow_c_10      # the name you recorded under
./tools/live_slam.sh --stop
```

---

## If something goes wrong

- **`[abort] ...` in the terminal:** the follower stopped itself and sent zeros. Paste the
  reason to me. Nothing else is needed.
- **`REFUSING ...`:** nothing was published. Paste it to me.
- **Leaving the follower:** after any stop, it never moves the robot again until you type a
  new `go`.
