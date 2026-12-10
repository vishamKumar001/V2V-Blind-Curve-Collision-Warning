# Changelog

## v1.0.0 (10 December 2026): release

This is the first complete release of the blind-curve V2V collision warning and safety advisory system. It packages the MATLAB digital twin and the QNX real-time component together, with consistent naming.

**Highlights:**
- **QNX real-time warnings:** HIGH, CLEAR or STALE at 20 Hz, with delay compensation based on message generation time.
- **QNX safety-path advisory:** brake, or a kerb-side shift of up to 2.2 m; left-hand traffic by default.
- **QNX handles MATLAB scenario resets** (sender restarts) without getting stuck on STALE, and runs until Ctrl+C.
- **MATLAB QNX mode** shows QNX's decisions only, keeps the simulation locked to the wall clock, and logs QNX values to CSV.
- **The MATLAB offline planner follows left-hand traffic:** Vehicle A evades towards its own kerb.

**Renamed in this release:**

| Before | v1.0.0 |
| --- | --- |
| `V2V_Digital_Twin_MATLAB_Complete/` | `BlindCurve_V2V_CollisionWarning_v1.0/matlab_digital_twin/` |
| `V2V_Collision_Warning_RT_CTRV.c` | `qnx_rtos/v2v_blind_curve_warning.c` |
| `CHANGES_2026-12-10.md`, `PATCH_NOTES_FIXED.md`, `DEVELOPMENT_STATUS.md`, `START_HERE.txt` | This changelog and the root `README.md` |

MATLAB class and file names are unchanged, so existing scripts and tests keep working.

## Earlier development (before v1.0.0)

- MATLAB twin with Scenario Builder, Live Twin, Model Lab and Experiments tabs.
- Sinusoidal, circular-arc and hairpin roads; offline fleet of 2–12 vehicles.
- Seven-field QNX packet schema; `TIME_SYNC` clock exchange; warning and diagnostic listeners on ports 5001 and 5002.
- QNX freshness check based on QNX-local receive time (`receive_time_s`). Kept in v1.0.0 for STALE detection.
- 9 December patch: the generation timestamp is kept through the simulated channel delay.

## Detailed changes

Offline mode is unchanged. All MATLAB display changes are behind `app.Bridge.Enabled`.

### QNX C source: `qnx_rtos/v2v_blind_curve_warning.c`

| Change | Function | Why |
| --- | --- | --- |
| Runs until Ctrl+C by default. `V2V_RUN_SECONDS=<n>` gives a fixed-length test run. | `main` | The old `TEST_DURATION_SEC = 100` stopped QNX in the middle of a demo. |
| A lower sequence with a newer generation time is accepted as a sender restart. Reordered or duplicate packets are still rejected. | `publish_raw_state` (now returns an outcome code), `communication_thread` | A MATLAB scenario reset restarts sequences at 1. QNX used to reject them and stay STALE. |
| State estimation wakes on a new generation time, not a new sequence. | `state_estimation_thread` | A sequence number can repeat after a restart. |
| Prediction uses the generation-time age (QNX now − `generation_time_ns`), never less than the receive age and capped at 1.0 s. STALE still uses the receive age. | new `prediction_age`, `collision_prediction_thread` | Network and channel delay were not compensated before, so TCPA ran late by the full delay. `V2V_DELAY_COMP=0` restores the old behaviour for an A/B comparison. |
| Counters for future-timestamp drops and sender restarts. Calculation time last/mean/max and maximum release lateness. | `communication_thread`, `collision_prediction_thread`, `main` | Evidence for the demo and the report. |

Packet formats are unchanged. The `ageA/ageB` fields of `V2V_WARNING` and `CTRV_PRED` now report the age used for prediction (HIGH/CLEAR) or the receive age (STALE).


### Level 2: QNX safety-path advisory (added later the same day)

| Change | Function | Why |
| --- | --- | --- |
| While HIGH, QNX tests 5 manoeuvres for Vehicle A against Vehicle B's CTRV prediction: brake in lane (3.5 m/s²); kerb-side shift 1.5 m + 2.0 m/s²; kerb-side shift 2.2 m + 2.8, 4.0 or 5.5 m/s². Each starts after a 0.25 s reaction, with a smooth (quintic) lateral shift and the current path curvature. Candidates over 5.4 m/s² lateral acceleration are skipped. Scoring matches the MATLAB planner: body contact (< 2.1 m centre to centre) dominates, then separation under 4 m, then effort. | new `advisory_position`, `plan_safety_advisory` | QNX now gives an escape advisory, not only a warning. |
| The previous choice is kept unless another scores better by 2.0. | `plan_safety_advisory` (hysteresis) | Near-equal options would otherwise alternate every 50 ms. |
| Sends `V2V_SAFETY_PATH,VEHICLE_A,<BRAKE\|LEFT\|RIGHT>,<lat_shift_m>,<decel_mps2>,<min_dist_m>` (negative shift = A's left) on port 5001 after each HIGH warning. The console prints `[WARN] ADVISORY for A: …` when the advice changes. `V2V_ADVISORY=0` turns it off. | new `send_safety_path_packet`, `warning_management_thread`, `main` | MATLAB already parses this packet. |
| `V2VDigitalTwinApp.applyVirtualDriverResponse` limits the advised target offset to the road width. The map draws the advisory the driver has latched. | MATLAB | QNX has no road map; the simulated driver stays on the road. |

**Boundaries:**
- This is advice. QNX sends no steering or brake command; the simulated driver in MATLAB chooses to follow it.
- QNX offers only kerb-side shifts, not shifts towards the oncoming lane, because it has no map. If Vehicle B is already offset towards A's kerb side, a kerb shift cannot clear it, and QNX then reports the least-bad option with negative body clearance.
- The kerb-side shift is capped at 2.2 m. In the default 2 × 3.6 m road, that leaves about 0.35 m between the car bodies.

**Closed-loop test** (real binary + Python plant and driver using the `VirtualWarningResponse` rules, straight road, head-on at 15 and 12 m/s, 40 ms delay):

| Driver follows QNX advisory | Minimum centre separation | Result |
| --- | --- | --- |
| Off | 0.08 m | Collision |
| On | 2.20 m | Avoided. QNX advised LEFT −2.2 m + 2.8 m/s² (left-hand traffic); the driver latched it about 0.3 s after HIGH. With `V2V_TRAFFIC_SIDE=RIGHT`: RIGHT +2.2 m, also avoided |

0 missed releases. Advisory planning took 0.19 ms at most (Linux x86).

### Left-hand traffic (both modes)

Vehicle A now evades towards its own kerb: **left**, for left-hand traffic as in India.

- **Before:** the offline planner had no traffic side. On the sinusoidal road it went left only because its CTRV prediction of B curved off the road to A's right. On the circular road it went right. QNX always went right.
- **Offline MATLAB:** `SafetyPathPlanner.TrafficSide = "LEFT"` (constant in `matlab_digital_twin/src/SafetyPathPlanner.m`). The candidate list is mirrored: kerb side first, the opposite side as a last resort, with the same decelerations and penalties. Test 1e now expects a negative (left) offset.
- **QNX:** `V2V_TRAFFIC_SIDE=LEFT` is the default; set `RIGHT` for right-hand traffic. Keep it the same as `TrafficSide` in MATLAB.
- **Checked with a Python port of the offline twin.** The port reproduces the old test 1e result (collision without response, 2.51 m with it, A ending right). With the left-hand list, A evades left and avoids on both the sinusoidal and circular roads: minimum 2.48 m in the app loop, 2.50 m in test 1e.

### Real-time pacing in QNX mode (after the first live QNX run)

**Problem seen in the live log.**
- The median TX interval was 0.805 s instead of 0.100 s, so MATLAB was running about 8× slower than real time.
- QNX was STALE in 131 of 138 log rows.
- HIGH appeared for a single 20 ms step, 1.2 s before the closest approach.
- QNX measures ages and predicts in real (wall-clock) seconds, so a slow MATLAB made its positions, turn rates and TCPA wrong.

**Changes (`matlab_digital_twin/V2VDigitalTwinApp.m`, QNX mode only; offline unchanged):**

| Change | Where |
| --- | --- |
| Each timer tick (40 ms spacing) simulates the wall-clock time that actually passed: n × 20 ms substeps, with the remainder carried to the next tick and at most 25 substeps (0.5 s) per tick | `onTimerTick`, `onPlayToggle` |
| The 5 s ground-truth look-ahead and the five-model evaluation run once per tick, not every substep. MATLAB's offline safety planner is skipped, because QNX mode never uses it | `stepSimulation` |
| Generation timestamp = `QnxEpochNs` + simulation time, so each timestamp matches the state it carries even when packets leave in a burst. The epoch is re-anchored when unset, when simulation time would run ahead of the QNX clock (for example the 10 reset pre-steps), or when it lags by more than 0.25 s | new `anchorQnxEpoch`; reset in `onResetClicked`, `onUdpToggle` |
| Redraw at most every 0.15 s; the status line updates once per tick | `onTimerTick`, `stepSimulation` |
| New "sim pace" figure: simulated seconds per wall-clock second. It replaces TX interval on the status line and is logged as the `SimPace` column. It should read about 1.00× | new `updateSimPace` |

C file: BRAKE advisories now send `0.000` instead of `-0.000`.

**Check (Python stand-in for the new loop, real QNX binary, deliberately slow 0.25–0.40 s redraws):**
- sim pace 1.00×;
- no STALE while the cars approach;
- HIGH about 2.7 s before the closest approach;
- the driver following the advisory latched LEFT −2.2 m and avoided the collision (2.20 m);
- 0 future-timestamp drops.

**Limit:** QNX reports STALE after 0.5 s without packets, so a single MATLAB redraw longer than 0.5 s will still cause a brief STALE. Watch the sim pace and the QNX status on the first run.

### Running on QNX

```sh
export V2V_OUTPUT_HOST=192.168.93.1   # Windows host as seen from the QNX VM
./v2v_blind_curve_warning       # runs until Ctrl+C
# optional:
V2V_RUN_SECONDS=120 ./v2v_blind_curve_warning
V2V_DELAY_COMP=0 ./v2v_blind_curve_warning   # old receive-age prediction, for comparison
V2V_ADVISORY=0 ./v2v_blind_curve_warning     # warnings only, no safety-path advisory
V2V_TRAFFIC_SIDE=RIGHT ./v2v_blind_curve_warning   # right-hand traffic (default LEFT)
```

### MATLAB

| File | Change |
| --- | --- |
| `matlab_digital_twin/src/QNXUdpBridge.m` | Keeps the newest `CTRV_PRED` for each horizon (1, 2, 5 s). New `qnxPredictedPath()` and `warningSnapshot()`. The clock offset is taken from a low-RTT sample: replies with RTT > 1.5 × best + 1 ms are ignored, and the sample is refreshed after 30 s. Re-sync runs every 1 s for the first 10 replies, then every 5 s. |
| `matlab_digital_twin/V2VDigitalTwinApp.m` | **QNX mode only:** the Warning State and Predicted dmin cards show QNX status, minimum distance and TCPA. The Collision Risk card shows QNX message ages. The map draws QNX's CTRV prediction and any QNX safety advisory; MATLAB's CV/CTRV lines and MATLAB's offline safety plan are no longer drawn. The chart plots QNX's predicted minimum separation. The event label leads with QNX. The status line shows TX intervals. **Both modes:** the live log has QNX columns (OFFLINE/NaN offline), and an "Export live log (CSV)" button writes to `logs/`. |
| `matlab_digital_twin/src/TrajectoryPredictor.m` | Comment only: `CTRV_QNX_Baseline` does not match the current QNX code. |
| `matlab_digital_twin/tests/run_twin_verification.m` | New section 2c: clock-sync filtering, warning snapshot, three-horizon path assembly. New check that the live log has the QNX columns. |

### Verified so far

- QNX C: compiles with gcc 13 on Linux. A unit harness passed 13 checks covering sequence restart, reorder, future timestamps, prediction-age rules, and TCPA under 300 ms delay.
- End-to-end on Linux loopback (the real binary plus a Python stand-in for MATLAB):
  - clock sync, warnings and diagnostics received;
  - the mid-run reset was accepted;
  - STALE 0.5 s after sending stopped;
  - 0 missed releases;
  - with 300 ms delay, TCPA was within 4 ms of the true value with compensation on, and 0.28 s late with it off.
- MATLAB: block-balance check only. **Run `matlab_digital_twin/tests/run_twin_verification.m` in R2025b before the demo.** It has not been run here.

### First live QNX run: checklist

1. Build on QNX and start it. The console should print "Run length: until Ctrl+C" and "Delay compensation: ON".
2. In MATLAB, select QNX VM sender. The status line should show "clock synced" with an RTT of a few ms.
3. Run the head-on scenario. The status line should show **sim pace about 1.00x**. QNX should stay CLEAR or HIGH, not flip to STALE.
4. Check that the cards show "QNX: CLEAR" then "QNX: HIGH" with TCPA counting down, and that a blue QNX path with three dots is drawn.
5. Click Reset scenario, then run again. QNX should print "sequence restarted" and keep reporting without staying STALE.
6. Set the delay to 300 ms and compare QNX TCPA with MATLAB's true closest time. Repeat with `V2V_DELAY_COMP=0`.
7. Tick **Driver follows advisory on A** with **Follow Safety Path** and run the head-on scenario. Expected:
    - the QNX console prints `ADVISORY for A: LEFT -2.2 m, …`;
    - Safety Path Advisory shows `QNX: LEFT -2.2m, decel …`;
    - a cyan "QNX advisory being followed" line appears;
    - Vehicle A moves left and slows, and the cars pass. Offline mode should also evade left.
8. Export the live log. Stop QNX with Ctrl+C and save the statistics printed on its console.
