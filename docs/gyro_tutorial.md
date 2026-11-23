# Robot Turn Control: Q&A Notes

Context: Teensy 4.x robot, MPU6050 gyro (Z axis), sketch `robot_gyro.ino` (Chassis subsystem).
Items marked **Correction** fix something I said earlier in the conversation.

---

## 1. Measuring bearing from gyro readings

**Question**

```text
how to measure bearing (degree) from gyro reading (degree per second)
```

**Answer**

A gyro measures angular *rate*, so heading is its integral over time:

```text
yaw(t) = yaw(0) + ∫ (rate(t) − bias) dt

discrete:   yaw[k] = yaw[k−1] + (raw_dps[k] − bias) × dt
```

Steps:

1. **Convert raw counts to deg/s.** For the MPU6050 at ±500 dps the sensitivity is 65.5 LSB per deg/s (131 at ±250, 32.8 at ±1000, 16.4 at ±2000). `dps = raw / 65.5`.
2. **Subtract the zero-rate bias.** Average many readings while the robot is perfectly still (the sketch uses 500 samples at boot). Bias error matters a lot: an 11 dps error integrated for 2 s gives 22° of phantom rotation. That is the failure seen in the turn logs.
3. **Use the measured `dt`** from `micros()`, not an assumed period. If a gap is long (for example blocking mic DSP), skip that integration step.
4. **Wrap** the result to (−180°, 180°].
5. **Fix the sign convention.** The sketch uses CCW (left) positive. Set `GYRO_SIGN = -1.0f` if left turns read negative.

How the sketch does it (`Chassis::tickHeading()`, simplified):

```cpp
rate_ = raw - bias_;                                   // deg/s, bias removed
yaw_  = wrap180(yaw_ + rate_ * (dtUs * 1e-6f));        // integrate over elapsed time
```

Example: rotating at 90 dps for 0.5 s gives 90 × 0.5 = 45°.

**Heading vs. bearing**

- The gyro only gives a *relative* heading (`yaw`, which is 0 at boot). It has no absolute north; that would need a magnetometer.
- The acoustic (TDOA) angle θ is measured relative to the robot's forward axis. The world bearing of the source is `yaw_at_measurement + θ`, and the turn needed now is `(yaw_at_measurement + θ) − yaw_now`.
- The current sketch's `TURN NAN` turns by `ctx->bearing` directly as a relative angle. That is correct only because the robot has not moved between the measurement and the turn.

**Accuracy limits**

- Gyro integration drifts (random walk), so heading error grows with time. For 1–2 s turns it is small. Over minutes it wanders.
- A shifted bias is the main practical error. The sketch re-measures the bias for 150 ms before every turn and drive.
- Integration pauses while blocking code runs (mic DSP, chirp or AFSK transmit). That is fine as long as the robot is stationary during those steps.

**Sanity checks:** boot the robot still, rotate it by hand exactly 90° to the left, and press `g`. Yaw should read about +90. If the sign is wrong, flip `GYRO_SIGN`. If the scale is wrong, check the range setting and the 65.5 constant.

---

## 2. The three-stage closed-loop turn and why it is needed

**Question**

```text
Three-Stage Closed-Loop Motor Control and why they are needed:

* Coast Cutoff: Predicts where the robot will stop if power is cut immediately (`remaining = err - TURN_COAST_S * rate_`). If `remaining` flips sign relative to `err`, sets `cmd = 0` so momentum carries it into the target without overshooting.
* Cruise Phase (`|err| > 12.0°`): Drives at full turning power (`TURN_PWM_MAX = 200`) in the direction of the target (`dir`).
* Creep Pulse Phase (`|err| <= 12.0°`): Overcomes motor static friction near the target by firing short 40 ms pulses (`TURN_PULSE_ON_MS`) at minimum moving power (`TURN_PWM_MIN = 160`) every 150 ms (`TURN_PULSE_PERIOD_MS`).
```

**Answer**

Your description of what each stage does is accurate. The reason for three stages is two physical facts measured on this robot:

1. **Motor dead zone.** At PWM 137 it does not move at all. At 200 it turns at roughly 90 dps. A normal proportional controller (command ∝ error) produces small commands near the target, and those do nothing.
2. **Low rotational inertia.** After power is cut, rotation stops in about 50 ms and roughly 0.8–0.9° at about 63 dps. That is a coast time of about 0.014 s.

A simple controller therefore either does not move near the target (stiction) or overshoots (full power until the target). The three stages split the job:

| Stage | When | Action | Why it is needed | Without it |
|---|---|---|---|---|
| **Cruise** | `\|err\| > TURN_CREEP_DEG` | Full `TURN_PWM_MAX` toward the target | Covers most of the angle quickly, at a PWM known to move the robot | Too slow, or stalled at low commands |
| **Coast cutoff** | `err − TURN_COAST_S × rate` changes sign | `cmd = 0` | Uses the robot's own coast to arrive at the target | Overshoot past the target |
| **Creep pulses** | `\|err\| ≤ TURN_CREEP_DEG` | Short pulses at `TURN_PWM_MIN` every `TURN_PULSE_PERIOD_MS` | Gives small, controlled nudges the robot can actually respond to | Stops short, or oscillates around the target |

Order of evaluation in `updateTurn()`:

1. If `|err| < TURN_TOL_DEG`, stop the motors. Return `SUCCESS` once `|rate| < TURN_RATE_OK_DPS` has held for `TURN_HOLD_MS`.
2. Otherwise check the coast predictor. If it flips sign, `cmd = 0`.
3. Otherwise, if `|err| > TURN_CREEP_DEG`, cruise.
4. Otherwise, creep pulses.

Notes:

- The coast predictor is a linear approximation: it assumes the robot travels `rate × TURN_COAST_S` more degrees after power is cut.
- The numbers in your question (`TURN_COAST_S = 0.08`, 40 ms pulses) match your pasted file. The file I delivered uses 0.02 s, 80 ms pulses, plus stall escalation (creep PWM rises by 15 per stalled pulse period up to 255, and backs off when a period moves the robot more than 3°).
- Tolerance also acts as a cutoff: step 1 runs *before* the control law. With `TURN_TOL_DEG = 10` the motors are cut when the error drops below 10°, so the turn ends with roughly 8–10° of error. For accurate turns, lower the tolerance.
- See questions 4 and 5 for why `TURN_CREEP_DEG = 12` caused the stall.

---

## 3. What `TURN_CREEP_DEG`, `TURN_COAST_S` and `TURN_PWM_MIN` are, and when to change them

**Question**

```text
TURN_CREEP_DEG
TURN_COAST_S
TURN_PWM_MIN
what are these parameters and should I increase or decrease in what situation
```

**Answer**

### `TURN_CREEP_DEG` (degrees)

The angular error below which the turn stops cruising and switches to creep pulses (which average only about a quarter of full power).

- **Decrease it when:** the robot stops short of the target, turns take too long, or it stalls in the creep band because the pulses are too weak. This was the failure in your log.
- **Increase it when:** the robot arrives at the target too fast and overshoots even with the coast cutoff (higher cruise speed or a fresh battery), so you want a longer slow-down zone.
- **Rule of thumb:** keep it only a few degrees above `TURN_TOL_DEG` (for example tolerance 4°, creep 6–7°). The band between the tolerance and the creep zone is covered only by the weak pulses, so a wide band is where the robot gets stuck.

### `TURN_COAST_S` (seconds)

The assumed coast time after power is cut. The predictor cuts power when `err − TURN_COAST_S × rate` changes sign.

- **Measure it:** `coast_s ≈ (yaw change after power cut) ÷ (rate at the moment of the cut)`. From your log, about 0.8–0.9° at 63 dps gives roughly 0.013–0.014 s, so the delivered file uses 0.02.
- **Increase it when:** the robot overshoots the target after the cutoff.
- **Decrease it when:** the robot stops short of the target after the cutoff, before creeping.
- If it is too large, power is cut too early and the robot stops short. If it is too small, the robot coasts past.

### `TURN_PWM_MIN` (PWM counts, 0–255)

The lowest PWM that reliably starts the robot moving from a standstill. It is the power of each creep pulse (in the delivered file it is the starting level, which rises if the robot stalls).

- **Measure it:** try 140, 150, 160, … with a charged battery and use the lowest value that starts motion every time.
- **Increase it when:** you hear clicking but yaw does not change, or `cmd=-160` repeats with no movement.
- **Decrease it when:** a single pulse moves the robot more than 1–2°, or it bounces back and forth around the target.
- It depends on battery charge, floor surface and driver voltage drop, so re-check it when conditions change. In your tests, 137 did not move the robot and 200 did.

### Symptom guide

| Symptom | Likely change |
|---|---|
| Yaw frozen, motors click, pulses repeat | Raise `TURN_PWM_MIN` or `TURN_PULSE_ON_MS` |
| Stops 5–12° short and sits there | Lower `TURN_CREEP_DEG` |
| Overshoots after the cruise phase | Raise `TURN_COAST_S` |
| Stops short after the cruise phase | Lower `TURN_COAST_S` |
| Each creep pulse jumps past the target | Lower `TURN_PWM_MIN` or `TURN_PULSE_ON_MS` |

---

## 4. Review of the analysis of the stalled turn

**Question**

```text
21:06:34.482 -> [turn] t=48618 yaw=-19.8 tgt=-44.8 err=-25.0 rate=-72.5 cmd=-200 inTol=0 still=0
21:06:34.548 -> [turn] t=48668 yaw=-23.7 tgt=-44.8 err=-21.1 rate=-77.9 cmd=-200 inTol=0 still=0
21:06:34.582 -> [turn] t=48718 yaw=-27.5 tgt=-44.8 err=-17.3 rate=-77.8 cmd=-200 inTol=0 still=0
21:06:34.648 -> [turn] t=48778 yaw=-30.4 tgt=-44.8 err=-14.4 rate=-71.1 cmd=-200 inTol=0 still=0
21:06:34.714 -> [turn] t=48833 yaw=-33.8 tgt=-44.8 err=-11.1 rate=-62.7 cmd=0 inTol=0 still=0
21:06:34.747 -> [turn] t=48883 yaw=-34.6 tgt=-44.8 err=-10.2 rate=10.2 cmd=0 inTol=0 still=0
21:06:34.820 -> [turn] t=48933 yaw=-34.6 tgt=-44.8 err=-10.2 rate=-0.1 cmd=-160 inTol=0 still=1
21:06:34.853 -> [turn] t=48983 yaw=-34.6 tgt=-44.8 err=-10.2 rate=-0.2 cmd=0 inTol=0 still=1
21:06:34.890 -> [turn] t=49033 yaw=-34.6 tgt=-44.8 err=-10.2 rate=-0.2 cmd=0 inTol=0 still=1
21:06:34.969 -> [turn] t=49083 yaw=-34.6 tgt=-44.8 err=-10.2 rate=-0.3 cmd=-160 inTol=0 still=1

Do you agree with the below analysis for the  above case when motor stuck and not turning

Timeline Breakdown of What Happened

* 1. Cruise Phase (`t=48618` to `48778`) — Working Properly:
   * The robot rotates cleanly toward `tgt=-44.8°` at full cruise PWM (`cmd=-200`), reaching peak angular velocity around `-77.9 dps`.
* 2. Coast Cutoff (`t=48833` to `48883`) — Slightly Too Early:
   * At `t=48833` (`err=-11.1°`, `rate=-62.7 dps`), the coast predictor calculates `remaining = -11.1 - (0.08 * -62.7) = -6.08°` (and on a loop pass right before printing, `remaining` crossed zero), cutting motor power to `cmd=0`.
   * The chassis stops abruptly at `yaw=-34.6°` (`err=-10.2°`), even rebounding slightly (`rate=10.2 dps` at `t=48883` due to wheel backlash or carpet elasticity).
* 3. Creep Pulse Stall (`t=48933` to `52118`) — Root Cause of Timeout:
   * Because `|err| = 10.2°` is just barely outside `TURN_TOL_DEG = 10.0°` (`inTol=0`), the controller refuses to finish.
   * It enters the creep-pulse loop (`cmd=-160` for `40 ms` every `150 ms`), which you can see firing on every third 50 ms debug print (`48933`, `49083`, `49233`, ..., `52068`).
   * Why it didn't budge: Starting from a dead stop (`still=1`), a 40 ms pulse at PWM `160` lacks enough impulse to overcome static friction (stiction) on your surface—`yaw` stays completely frozen at `-34.6°` for 3.2 seconds until `TURN` hits its 4,000 ms timeout.
```

**Answer**

**Verdict:** I agree with parts 1 and 3. I disagree with part 2. The cutoff at t=48833 was not the coast predictor, and the real root cause is wider than the analysis says.

**Part 1, cruise: agree.** The robot turns cleanly at `cmd=-200`, peaking near −78 dps.

**Part 2, "coast cutoff slightly too early": disagree.** The analysis's own number shows why:

```text
remaining = err − TURN_COAST_S × rate
          = −11.1 − (0.08 × −62.7)
          = −11.1 + 5.02
          = −6.08
```

`remaining` (−6.08) has the same sign as `err` (−11.1), so the coast cutoff is *not* triggered. For the sign to flip you would need `|err| ≤ 0.08 × |rate|`, which is about 5–6°, but the error was 11° or more. So the "remaining crossed zero on a loop pass right before printing" claim is not supported by the numbers.

What actually produced `cmd=0` is the creep branch:

- At `t=48778`, `err = −14.4`, which is more than 12° away, so the robot is still cruising (`cmd=-200`).
- At `t=48833`, `err = −11.1`, which is less than `TURN_CREEP_DEG = 12`, so the controller has switched to creep pulses.
- Creep pulses are on for only 40 ms of every 150 ms. During the "off" 110 ms, `cmd = 0`.
- Rate drops from −62.7 dps to about 0 in roughly 50 ms because power was removed 11° early. The robot came to rest at −34.6°, 10.2° short.

Two smaller points:

- The `cmd=` column shows the *previous* control pass's command, because the line is printed before the new command is computed. Reading it as the current command can mislead.
- The `+10.2 dps` rate at t=48883 could be a mechanical rebound, but it could also be gyro offset or noise. The log cannot tell which.

**Part 3, creep stall: agree**, with one addition. The numbers fit: yaw is frozen at −34.6° for about 3 s while `cmd=-160` repeats about every 150 ms (48933, 49083, 49233, …). Pulses of 40 ms at PWM 160 do not move the robot from rest. The robot also stopped just 0.2° outside tolerance.

**Root cause as I now see it (three things together):**

1. **The creep zone starts too early.** At 12° the robot is still moving at 63–78 dps, and switching to pulses cuts the average power to about a quarter.
2. **The pulses are too weak** (40 ms at PWM 160) to break static friction.
3. **Tolerance is below the creep zone** (10° vs. 12°). That leaves a 10–12° band where only the weak pulses act. The robot stopped at 10.2°, inside the band.

Whether the weak pulses come down to battery voltage or just static friction cannot be told from this log.

**Correction:** I previously attributed the early stop to the coast constant (0.08 being too large). For this log that was wrong. The cutoff came from the creep zone, not the coast predictor. Lowering `TURN_COAST_S` is still reasonable because the measured coast is about 0.014 s, but it would not have changed this event.

---

## 5. Review of the proposed fix

**Question**

```text
Do you agree with the below fix for the above problem?

How to Fix It in cfg
You have three straightforward tuning knobs in seq_sup_sub_case1_merged.cpp to eliminate this stall:

Increase Creep Pulse Power or Duration (Primary Fix):

Raise TURN_PWM_MIN from 160 to 175–185 (or increase TURN_PULSE_ON_MS from 40 to 65–80 ms) so a single creep pulse reliably overcomes static friction and nudges the chassis by 1°–2°.

Trim TURN_COAST_S Slightly:

Lower TURN_COAST_S from 0.08f to 0.05f–0.06f. Your robot decelerated faster than 0.08 s predicted (rate dropped from -62.7 dps to 0 in ~50 ms, traveling only 0.8°), so cutting power slightly later will let the main cruise phase carry the robot directly inside ±10° without needing creep pulses at all.

Widen TURN_TOL_DEG (If Accuracy Allows):

If ±12° is accurate enough for driving toward the acoustic bearing in CHIRP_DIST_MOVE_14, increasing TURN_TOL_DEG from 10.0f to 12.0f (matching TURN_CREEP_DEG) would have accepted err=-10.2° immediately at t=48933.
```

**Answer**

**Verdict:** one of the three is right, one rests on a wrong premise, one is a valid workaround. The most important fix is missing.

| Proposed fix | My verdict |
|---|---|
| **1. Stronger or longer creep pulses** | **Agree.** The direction is right. The exact numbers (175–185 PWM, 65–80 ms) are guesses, so measure them. Your data points are: no motion at 137, motion at 200. Stall escalation (raise the PWM each period that fails to move the robot) is more robust than a hard-coded value. |
| **2. Lower `TURN_COAST_S` to 0.05–0.06** | **Partly agree.** The observation is right: the robot coasts only about 0.8–0.9° from 63 dps, which is about 0.014 s, far below 0.08. But the stated benefit is wrong. As shown in question 4, the cut at t=48833 did not come from the coast predictor, so this change would not have prevented the stall. Also 0.05–0.06 is still 3–4 times larger than the measured coast. Use about 0.02. |
| **3. Widen `TURN_TOL_DEG` to 12** | **Valid workaround.** The turn would have finished at t=48933. The cost is accuracy: tolerance also acts as the power cutoff, so a 12° tolerance means the robot can finish up to about 11° off the bearing. It also leaves the underlying stall in place for any smaller tolerance you use later. |

**Missing fix (the main one): lower `TURN_CREEP_DEG`.** The robot lost power at 12° because the creep zone began there, while it was still turning at 63–78 dps. With a smaller creep zone the cruise phase carries the robot much closer to the target, and the coast cutoff then handles the final approach.

**Suggested starting values**

For precise turns (the tolerance is also the cutoff):

```cpp
constexpr float    TURN_TOL_DEG        = 4.0f;    // final accuracy
constexpr float    TURN_CREEP_DEG      = 7.0f;    // only a few degrees above the tolerance
constexpr float    TURN_COAST_S        = 0.02f;   // measured about 0.014 s
constexpr uint32_t TURN_PULSE_ON_MS    = 80;
constexpr int      TURN_PWM_MIN        = 160;     // MEASURE, with stall escalation on top
```

If you keep `TURN_TOL_DEG = 10`, also set `TURN_CREEP_DEG` to 10 or less, so there is no band where only weak pulses act. The final heading error will be roughly 8–10°.

**State of the delivered `robot_gyro.ino`:** it already has `TURN_COAST_S = 0.02`, 80 ms pulses, stall escalation and back-off. `TURN_CREEP_DEG` is still 12.0 and has not been changed.

## 6. As of 11-22-2026, value I used -- this seems to work and find sound source
```cpp
  constexpr int     TURN_PWM_MAX     = 200;     // cruise PWM while far from target
  constexpr int     TURN_PWM_MIN     = 175;     // lowest PWM that reliably moves the robot
  constexpr float   TURN_COAST_S     = 0.05f;   // coast time: effective robot turn time after power is cut off;  cut power when err < rate * this; note that a decelerating robot slows down linearly rather than staying at full speed until stopping 
  
  constexpr float   TURN_CREEP_DEG   = 12.0f;   // inside this error, use pulses (reduced power to motors) instead of cruise
  constexpr uint32_t TURN_PULSE_ON_MS     = 40; // creep pulse length; 40 out of 150, motor power on, the rest dead -- this reduced motor power
  constexpr uint32_t TURN_PULSE_PERIOD_MS = 150;// creep pulse period (off time = period - on)

  constexpr float   TURN_TOL_DEG     = 10.0f;   // user accepts this error when directing to sound source
  constexpr float   TURN_RATE_OK_DPS = 5.0f;    // must be nearly still to finish
  constexpr uint32_t TURN_HOLD_MS    = 120;     // must stay in tolerance AND still for this long (ms) after motors cut off before declaring success
  constexpr uint32_t TURN_ZERO_MS    = 150;     // before turn, stand still for this duration and re-measure gyro bias before every turn
  constexpr float   TURN_ZERO_MAX_SD_DPS = 2.0f;// skip the re-zero if standard deviation of readings are larger (gyro is noisier) than this (robot moving)
```



