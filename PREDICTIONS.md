# Predictions, written before the racing line and MPC exist

Written 2026-12-15, after the car identification and the Bristol grip sweep, and
before the Red Bull Ring sweep finished, before any racing line was computed and
before any MPC code was written. Simulation only (RoboRacer Sim `v0.1`, commit
`5f47d6c`, MuJoCo/MJX on CPU).

## What is already known

- Stock pure pursuit laps Bristol in 24.2 s (flying). With its speed caps lifted
  it laps in 18.1 s, and lateral acceleration never passes 2.8 m/s^2: Bristol is
  close to flat-out at the car's ~4.9 m/s top speed.
- Stock pure pursuit covers about 414 to 420 m in 120 s on all three circuits,
  so it is limited by its 3.75 m/s cap, not by corners.
- Open-loop circles reached 6 to 8 m/s^2 lateral acceleration, with up to
  1.8 m/s of side slip. Kinematic curvature holds to about 4% at 1 m/s.
- Acceleration from rest is about 7 m/s^2; 90% of top speed in 0.66 s.
- The simulator is deterministic apart from a ~5 cm spawn jitter, so repeated
  seeds are a repeatability check, not statistical evidence.

## Design

Two lines (track centre line, minimum-curvature line) times two controllers
(the simulator's pure pursuit, my MPC), all four using the same speed-profile
generator with the same acceleration limits. Stock pure pursuit is reported
separately as the "as shipped" reference. Metrics: flying lap time, peak
distance from the intended line, off-track frames, crashes.

## Predictions

| # | Prediction | Refuted if |
|---|---|---|
| P1 | On Bristol the four configurations finish within 3% of each other in flying lap time. | spread > 3% |
| P2 | On Red Bull Ring and Spa the minimum-curvature line is 3% to 10% faster than the centre line under the same controller and limits. | gain < 3% or > 10% on either circuit, for either controller |
| P3 | Lifting the stock speed caps (stock pure pursuit to pure pursuit with the shared profile, centre line) cuts lap time by more than 20% on every circuit, and is the largest of the three effects (profile, line, controller). | < 20% anywhere, or another effect is larger |
| P4 | On the same line and profile, MPC and pure pursuit lap within 2% of each other, but MPC's peak distance from the line is at least 30% lower on Red Bull Ring and Spa. | lap gap > 2%, or error reduction < 30% on either |
| P5 | The highest lateral-acceleration limit at which a lap is completed with no off-track frames is higher for MPC than for pure pursuit on Red Bull Ring, and MPC's best clean lap is 1% to 5% faster. | limits equal or reversed, or gain outside 1% to 5% |
| P6 | The MPC uses a kinematic bicycle model, so its peak line error at the highest clean limit is more than twice its error at half that limit. | ratio <= 2 |
| P7 | Median MPC solve time is under the 20 ms control period on this Mac's CPU; the 99th percentile is under 40 ms. | either bound exceeded |

## What would change the plan

- If P6 holds strongly (error grows fast with slip), the next step is a dynamic
  bicycle model identified from the logged circles, not more tuning.
- If MPC is no better than pure pursuit on tracking error anywhere, that is the
  result and it gets reported as such.

## Extension: raised speed cap (added 2026-12-15, before any run above 5 m/s)

Added after the offline line computation showed that at the stock 5 m/s cap the
profile-predicted gain from the better line is only about 1.5% (Red Bull Ring
90.0 s to 88.5 s at 6 m/s^2), because the car is limited by top speed, not grip.
P2 is therefore expected to be refuted at the stock cap; it stays as written.
At the time of writing, the Bristol four-way comparison had run and the Red Bull
Ring and Spa comparisons had not finished. Nothing had been run above 5 m/s.

The simulator's own teleop mode raises the cap to 10 m/s, so a higher cap is a
supported condition. The extension uses `maximum_target_speed = 8` on Red Bull
Ring, with acceleration limits re-measured at that cap first.

| # | Prediction | Refuted if |
|---|---|---|
| E1 | At the 8 m/s cap the minimum-curvature line is 3% to 10% faster than the centre line under the same controller and limits. | gain outside 3% to 10% for either controller |
| E2 | The highest lateral-acceleration limit with a clean lap (no off-track frames, no crash) is higher for MPC than for pure pursuit, and MPC's best clean lap is 1% to 5% faster. | limits equal or reversed, or gain outside 1% to 5% |
| E3 | The kinematic MPC's peak line error at its highest clean limit is more than twice its error at half that limit. | ratio <= 2 |

## Outcome (2026-12-15)

Simulation only. Flying lap times are the simulator's own; an independent timer
built from logged positions crossing the start gate agrees to 0.02 s on every
run that has one. (My first independent timer, from track progress, was up to
1.5 s off on the racing line, because progress does not advance by exactly one
lap there. It is not used for any result.) One run per setting: the simulator
is deterministic, so there are no error bars.

### Stock 5 m/s cap, shared speed profile at 6 m/s^2 (old speed rule)

Bristol, Spa and the centre lines were not rerun under the later speed rule, so
the Spa finding in P4 (MPC tracks worse there) is untested under it.

| Circuit | Shipped pure pursuit | PP, centre | MPC, centre | PP, racing line | MPC, racing line |
|---|---|---|---|---|---|
| Bristol | 24.22 | 17.72 | 17.72 | 17.72 | 17.72 |
| Red Bull Ring | 124.40 | 91.48 | 91.74 | 90.04 | 90.10 |
| Spa | 200.74 | 147.82 | 148.20 | 146.18 | 146.30 |

Peak distance from the line, m (PP / MPC): Bristol 0.054 / 0.019 centre, 0.041 /
0.020 racing line; Red Bull Ring 0.387 / 0.369, 0.194 / 0.140; Spa 0.226 /
0.302, 0.110 / 0.134. Red Bull Ring racing line by limit: 3.0: 0.077 / 0.034;
4.5: 0.075 / 0.024; 6.0: 0.194 / 0.140; 7.5: 0.351 / 0.357.

### 8 m/s cap, Red Bull Ring (old speed rule)

Flying lap (s) and peak distance from the line (m). Both controllers read their
target speed at the look-ahead point, so they share one look-ahead cap (2.6 m).

| Limit (m/s^2) | PP, racing line | MPC, racing line |
|---|---|---|
| 4.5 | 60.76, 0.193 | 60.88, 0.045 |
| 5.0 | 60.06, 0.367 | 60.16, 0.112 |
| 5.5 | leaves track | 59.60, 0.179 |
| 6.0 | leaves track | 59.18, 0.247 |

Other runs at this cap: centre line at 4.5, PP 63.42 (2.6 m cap) and MPC 63.52
(1.25 m cap); centre line at 6.0, PP 61.44 and MPC 61.60; MPC racing line with
the 1.25 m cap, 64.24 at 3.0 (peak 0.034), 60.76 at 4.5, 59.02 at 6.0 (peak
0.161). At 7.5 both leave the track.

Two corrections were made along the way, both found in review:

- With the simulator's own 1.25 m look-ahead cap (set for 5 m/s) pure pursuit
  weaves on the opening straight at 7 m/s. On the racing line it left the track
  at every limit; on the centre line it finished a lap in 61.24 s with 311
  off-track frames. The cap was raised to 2.6 m, from its own look-ahead rule at
  7.7 m/s, and not tuned further.
- The first version raised that cap for pure pursuit only, which also changed its
  speed plan, and reported limits of 4.5 against 6.0 and a 2.9% margin. The table
  above replaces it: same rule for both, finer grid, smaller margin.

### Verdicts

| # | Verdict | Evidence |
|---|---|---|
| P1 | Supported | all four Bristol laps 17.72 s; the circuit is flat-out |
| P2 | Refuted | racing-line gain 1.6% to 1.8% (Red Bull Ring), 1.1% to 1.3% (Spa); below 3% |
| P3 | Supported | lifting the stock caps: -26.8%, -26.5%, -26.4%; far larger than line or controller |
| P4 | Refuted | lap gap under 0.3%, but the peak-error cut is 5% and 28% on Red Bull Ring, and on Spa MPC is worse (+34%, +22%) |
| P5 | Refuted | no off-track frames at any limit tested (up to 7.5) for either controller; MPC's best lap is 0.1% slower |
| P6 | Supported | peak error 0.357 m at 7.5 against 0.034 at 3.0 and 0.024 at 4.5 |
| P7 | Supported | median solve at most 0.73 ms, 99th percentile at most 1.23 ms, against a 20 ms period (stock-cap runs) |
| E1 | Supported | racing line 4.2% (PP) and 4.3% (MPC) faster at 4.5; 4.2% (MPC) at 6.0 |
| E2 | Supported | highest clean limit 6.0 for MPC, 5.0 for PP; best clean lap 59.18 against 60.06 s (1.5%). At the corner where PP leaves the track both cars are at the same apex speed (3.48 and 3.47 m/s at 5.5), slightly under the profile |
| E3 | Supported | peak error 0.161 m at 6.0 against 0.034 m at 3.0 (1.25 m look-ahead cap for both) |

### Reading (post hoc, not pre-registered)

- P6 and E3 hold, but not for the reason they were written. Pure pursuit's error
  grows the same way, so the kinematic model is not shown to be the cause.
- The error is one corner. On the Red Bull Ring racing line the largest errors at
  6.0 and 7.5, and the track departures checked at the 8 m/s cap, are at 141 to 142 m: a
  right-hander (radius about 2.3 m) at the top of a climb, where the grade falls
  from +14% to about zero within 10 m. A corner on a steady 6% descent asking for
  the same 5.9 m/s^2 (at 219 m) is tracked to 3 or 4 cm by both controllers. The likely cause is that
  the car goes light over the crest and the flat-ground speed profile does not know
  it. That is a hypothesis; it has not been tested.
- Inside the available grip (limits up to 4.5) the MPC tracks two to four times
  tighter. Once the plan asks for more grip than there is, no steering law helps.
- The MPC steers more: 0.32 to 0.49 rad/s RMS steering rate against 0.05 to 0.11
  for pure pursuit at the stock cap. Its weights were set once and never tuned.

### Limits

One simulator, one car, exact pose from physics (no localisation), one run per
setting, limits stepped by 0.5 to 1.5 m/s^2, and the 8 m/s cap on one circuit
only. E2's margin is small and depends on a pure pursuit whose look-ahead was
adjusted once; a better-tuned one could close it.

The extension section says the limits were re-measured at the 8 m/s cap first.
Acceleration was; the braking test then was invalid (the car spun). Measured
afterwards with steering held (`sysid.py`): 7.9 m/s^2 from 7 to 1 m/s, so the
6.0 used in the profile does have headroom.

### Next

Put the vertical curvature into the speed profile (less grip over a crest) and
re-run the 8 m/s sweep. Prediction to register first: the crest corner stops being
the limit, and both controllers gain a clean lap at a higher limit.

## Follow-up: the speed command, not the crest (2026-12-15, before any run of the fix)

The "crest" hypothesis was tested and is refuted. Measured tyre load through
s = 134 to 142 is 0.95 to 0.98 of static, against 0.98 to 1.03 at the s = 219
corner. The line itself never touches a kerb; the car reaches the kerb only after
running 0.18 m wide.

What differs at s = 141 (MPC, racing line, 6.0 m/s^2, 8 m/s cap, 2.6 m look-ahead):

- The plan asks for +3.0 to +4.0 m/s^2 while curvature is still 0.25 to 0.13 1/m;
  at s = 219 it asks for +1.2 to +2.4 at similar curvature.
- Both controllers read their speed target 1.25 to 2.6 m ahead. At s = 140 the
  command is 5.53 m/s against a plan of 4.40 and an actual 4.61.
- The car's speed loop is stiff: `vehicle.xml` gives each wheel 10 N per m/s of
  speed error (40 N per m/s in all, 3.55 kg), up to 34.6 N. A 1 m/s gap asks for
  more than the motor's whole force. The car achieved +1.8 and +0.3 m/s^2 there,
  with 0.66 m/s of side slip: the tyres were saturated.
- On the exit the line runs 0.18 m from the kerb (grip 0.9); pure pursuit then
  reaches gravel (0.55).

Fix tested: both controllers read the planned speed at `s + v * tau`, with
tau = 3.55 kg / 40 N per m/s = 0.089 s, the speed loop's own time constant. A
first-order loop given that command follows a ramp in the plan with no steady
lag. Steering is unchanged. A crest-aware profile is not built: the measured load
change is too small to matter.

| # | Prediction | Refuted if |
|---|---|---|
| F1 | 8 m/s cap, racing line: pure pursuit's highest clean limit rises from 5.0 to at least 6.0 m/s^2 (grid 4.5, 5.0, 5.5, 6.0, 7.5). | below 6.0 |
| F2 | MPC's peak line error on the last lap at 6.0 falls from 0.247 m to under 0.10 m. | 0.10 m or more |
| F3 | At every limit where both rules give a clean lap, flying lap time changes by less than 1%, for both controllers. | 1% or more anywhere |
| F4 | At 7.5 both controllers still leave the track. | either completes a clean lap |
| F5 | Stock 5 m/s cap, racing line, 7.5 m/s^2: peak error falls by more than half for both controllers (from 0.351 and 0.357 m). | less than half for either |

### Outcome of the speed-command fix (2026-12-15)

Red Bull Ring, racing line. Flying lap (s), peak distance from the line on the
last lap (m), off-track frames. "Old" is the look-ahead rule (2.6 m cap at 8 m/s,
1.25 m at 5 m/s), "new" reads the plan v x 0.089 s ahead. Steering is identical.

8 m/s cap:

| Limit | PP old | PP new | MPC old | MPC new |
|---|---|---|---|---|
| 4.5 | 60.76, 0.193 | 60.66, 0.106 | 60.88, 0.045 | 60.78, 0.032 |
| 5.0 | 60.06, 0.367 | 59.94, 0.112 | 60.16, 0.112 | 60.04, 0.050 |
| 5.5 | off track (191) | 59.34, 0.116 | 59.60, 0.179 | 59.44, 0.034 |
| 6.0 | off track (89) | 58.88, 0.120 | 59.18, 0.247 | 59.00, 0.123 |
| 6.5 | not run | 58.52, 0.212 | not run | 58.66, 0.163 |
| 7.0 | not run | 58.28, 0.331 | not run | 58.44, 0.228 |
| 7.5 | off track (115) | 58.12, 0.532, off track (12) | off track | 58.28, 0.313 |
| 8.5 | not run | not run | not run | 58.14, 0.546 |

6.5, 7.0 and 8.5 were added after the verdicts below, to place each
controller's limit; they do not change any verdict.

Stock 5 m/s cap (peak error only; lap times moved by 0.04 s at most):
PP 0.077, 0.075, 0.194, 0.351 old against 0.077, 0.073, 0.068, 0.266 new at
3.0, 4.5, 6.0, 7.5; MPC 0.034, 0.024, 0.140, 0.357 old against 0.029, 0.028,
0.083, 0.201 new.

The first pure-pursuit runs of the fix silently used the old rule (a code edit
that did not apply). They were deleted, the edit fixed, and every run now logs
how far its speed command leads the plan. Pure-pursuit runs under the new rule
log it (99th percentile 0.26 to 0.27 m/s at 8 m/s, against 1.13 under the old);
the MPC runs were made before the check existed and do not.

| # | Verdict | Evidence |
|---|---|---|
| F1 | Supported | pure pursuit's highest clean limit 6.0 (was 5.0); at 7.5 it has 12 off-track frames |
| F2 | Refuted (narrowly) | MPC peak at 6.0 fell from 0.247 to 0.123 m, not under 0.10 |
| F3 | Supported | largest change 0.3% (MPC at 6.0, 59.18 to 59.00 s); every change is faster |
| F4 | Refuted | MPC finishes 7.5 cleanly (58.28 s, peak 0.313 m) |
| F5 | Refuted | peak error at 7.5 fell 24% (PP) and 44% (MPC), not more than half |

### What this changes

- The corner at s = 141 was mainly a speed-command problem. With the new rule
  the largest errors at 7.5 are spread over three corners (s = 221, 141, 275 for
  the MPC) instead of concentrated at one.
- E2 was measured under the old rule and no longer holds. Under the new rule:
  - At every limit both finish, pure pursuit laps 0.1 to 0.3% faster. It drives a
    0.2 to 0.3 m shorter path and stays 0.02 to 0.04 m/s closer to the planned
    speed in slow sections; both effects are small.
  - The MPC tracks the line tighter at every limit up to 7.0 (for example 0.034
    against 0.116 m at 5.5, 0.228 against 0.331 m at 7.0).
  - Pure pursuit is clean up to 7.0 and leaves the track at 7.5 (12 frames); the
    MPC is clean at 8.5, the highest limit run, so its limit is not yet found.
  - Best clean laps: MPC 58.14 s (at 8.5), pure pursuit 58.28 s (at 7.0), a 0.24%
    difference. Lap times flatten above 7.0 for both: the car runs out of grip,
    not the plan, so a higher clean limit buys almost nothing.
- The post hoc note that both controllers' errors grow with the limit (P6, E3)
  now has a partial cause: part of that growth was the speed command. F5 shows it
  is not all of it.

### Next

Lidar localisation, scored by how much lap time and margin the stack loses when
it has to estimate where it is.
