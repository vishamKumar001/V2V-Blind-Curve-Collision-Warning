# QNX RTOS component: `v2v_blind_curve_warning.c`

This program runs the real-time side of the system. It receives V2V states from the MATLAB digital twin, predicts both vehicles with CTRV, sends HIGH, CLEAR or STALE warnings at 20 Hz, and while HIGH also sends a safety-path advisory for Vehicle A.

## Build

1. In QNX Momentics, create a QNX C project for your QNX 8.0 target (for example x86_64 for the VM).
2. Add `v2v_blind_curve_warning.c` as the only source file.
3. Use the same libraries as the build that already worked for you: the math library (`m`), plus the socket library (`socket`) if your SDP needs it for `socket`, `sendto` and `inet_aton`.
4. Build and copy the binary to the target.

## Run

```sh
export V2V_OUTPUT_HOST=192.168.93.1      # MATLAB host address as seen from QNX
./v2v_blind_curve_warning                # runs until Ctrl+C
```

The SCHED_FIFO worker threads (priorities 10–25) need permission to use real-time priorities. If thread creation fails, the program stops and prints the reason.

### Settings

| Variable | Default | Effect |
| --- | --- | --- |
| `V2V_OUTPUT_HOST` | `192.168.93.1` | Where warnings (5001) and diagnostics (5002) are sent |
| `V2V_RUN_SECONDS` | `0` (until Ctrl+C) | Fixed-length test run |
| `V2V_DELAY_COMP` | on | `0` predicts with receive age only, for before/after comparison |
| `V2V_ADVISORY` | on | `0` sends warnings only, with no `V2V_SAFETY_PATH` |
| `V2V_TRAFFIC_SIDE` | `LEFT` | `RIGHT` for right-hand traffic; must match `SafetyPathPlanner.TrafficSide` in MATLAB |

## Expected console output

At startup:

```
[MAIN] Run length: until Ctrl+C
[MAIN] Delay compensation: ON (generation-time age, capped 1.0 s)
[MAIN] Traffic side: LEFT (advisory shifts towards A's left kerb)
[MAIN] Safety-path advisory: ON (brake / kerb-side shift <= 2.2 m, advice only)
[THREAD] ... created with SCHED_FIFO priority 20 / 15 / 10 / 25
[MAIN] All four worker threads are running
```

During a run you should see lines like `[WARN] HIGH: CTRV predicted separation ...` and `[WARN] ADVISORY for A: LEFT -2.2 m, 2.8 m/s2 ...`. After a MATLAB reset, `[COMM] VEHICLE_A sequence restarted at 1 ...` is normal.

At Ctrl+C the program prints:
- prediction cycles and missed releases;
- calculation time (last/mean/max);
- maximum release lateness;
- advisories planned and maximum planning time;
- packet counts.

Save this output as timing evidence.

## Threads

| Thread | Priority | Role |
| --- | --- | --- |
| Communication | 25 | UDP receive, `TIME_SYNC` replies, validation, sequence and restart handling, yaw rate |
| State estimation | 20 | Passes the latest state to prediction |
| Warning management | 15 | Sends `V2V_WARNING`, and `V2V_SAFETY_PATH` while HIGH |
| CTRV prediction | 10 | 20 Hz absolute-time cycle: ages, freshness, CTRV, closest approach, advisory, diagnostics |
