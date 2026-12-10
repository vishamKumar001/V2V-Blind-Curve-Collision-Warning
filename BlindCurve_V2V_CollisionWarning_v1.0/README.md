# Blind-Curve V2V Collision Warning and Safety Advisory

**Version 1.0.0 · 10 December 2026**

This system predicts collisions between two vehicles approaching a blind curve, using vehicle-to-vehicle (V2V) messages. It runs on the QNX Neutrino real-time OS. It compensates for communication delay, warns the driver, and recommends an escape manoeuvre. A MATLAB digital twin simulates the road, the vehicles and the V2V channel, and shows the outcome when a driver follows the advice.

This is a software prototype. QNX gives warnings and advice; it sends no steering or brake commands. It has not been tested on a vehicle, on V2V radio hardware, or for hard real-time certification.

## Package contents

```
BlindCurve_V2V_CollisionWarning_v1.0/
├── README.md                      this file
├── CHANGELOG.md                   version history and verification notes
├── matlab_digital_twin/           MATLAB R2025b digital twin
│   ├── launch_twin.m              start the app
│   ├── V2VDigitalTwinApp.m        app: Scenario Builder, Live Twin, Model Lab, Experiments
│   ├── src/
│   │   ├── CurvedRoadModel.m          sinusoidal / circular-arc / hairpin roads, line of sight
│   │   ├── VehicleTwinPlant.m         ground-truth Vehicle A and B, 5 s look-ahead
│   │   ├── V2VChannelSimulator.m      GPS noise, delay, jitter, packet loss
│   │   ├── TrajectoryPredictor.m      offline CV / CTRV / uncertainty-aware prediction
│   │   ├── SafetyPathPlanner.m        offline escape planner (TrafficSide = "LEFT")
│   │   ├── VirtualWarningResponse.m   simulated driver (brake / follow advice)
│   │   ├── QNXUdpBridge.m             UDP link and clock sync with QNX
│   │   ├── DigitalTwinEvaluator.m     benchmark, parameter sweep, recorded results
│   │   └── OfflineFleetSimulator.m    extra display-only vehicles
│   └── tests/
│       └── run_twin_verification.m    automated checks
└── qnx_rtos/
    ├── README.md                  build and run on QNX
    └── v2v_blind_curve_warning.c  QNX real-time warning and advisory program
```

## Two operating modes

| | Offline simulation | QNX-connected |
| --- | --- | --- |
| Predicts and warns | MATLAB `TrajectoryPredictor` | QNX, at 20 Hz |
| Plans the escape | MATLAB `SafetyPathPlanner` (uses the road map) | QNX advisory planner (no map) |
| Clock | Simulation time | Real time; the simulation is locked to the wall clock |
| Shown on screen | MATLAB predictions and MATLAB safety path | QNX status, distance, TCPA, predicted path and advice |
| Simulated driver follows | MATLAB plan | QNX advice |

## Quick start

### 1. Verify

In MATLAB R2025b, set the Current Folder to `matlab_digital_twin`, then run:

```matlab
run('tests/run_twin_verification.m')
```

The last line should read `ALL V2V DIGITAL TWIN CHECKS PASSED`.

### 2. Offline demo

```matlab
launch_twin
```

1. In Scenario Builder, choose the road, speeds and delay, then select **Offline simulation**.
2. Click **Run scenario**.
3. Tick **Driver follows advisory on A** (Follow Safety Path) to see the avoidance manoeuvre.

### 3. QNX-connected demo

1. Build and start `qnx_rtos/v2v_blind_curve_warning.c` on the QNX VM. See `qnx_rtos/README.md`.
2. In MATLAB, set Run mode to **QNX VM sender**, confirm the QNX IP and port 5000, then click **Run scenario**.
3. Expect the following:
    - the status line shows **clock synced** and **sim pace about 1.00x**;
    - the cards show **QNX: CLEAR**, then **QNX: HIGH**;
    - QNX's predicted path (three points) appears on the map;
    - with the driver box ticked, Vehicle A follows QNX's advice (`LEFT -2.2 m`) and avoids the collision.
4. Use **Export live log (CSV)** to save the run to `matlab_digital_twin/logs/`.

## UDP interface

| Direction | Port | Message |
| --- | --- | --- |
| MATLAB → QNX | 5000 | `VEHICLE_A\|VEHICLE_B,seq,x_m,y_m,speed_mps,heading_deg,generation_time_ns` |
| MATLAB ↔ QNX | 5000 | `TIME_SYNC,nonce,t1` → `TIME_SYNC_REPLY,nonce,t1,t2,t3` |
| QNX → MATLAB | 5001 | `V2V_WARNING,VEHICLE_A,VEHICLE_B,HIGH\|CLEAR\|STALE,min_m,tcpa_s,ageA_s,ageB_s` |
| QNX → MATLAB | 5001 | `V2V_SAFETY_PATH,VEHICLE_A,BRAKE\|LEFT\|RIGHT,lat_shift_m,decel_mps2,min_m` (a negative shift means A's left) |
| QNX → MATLAB | 5002 | `CTRV_PRED`, 14 fields: predicted A and B positions at 1, 2 and 5 s |

## Key parameters

| Parameter | Value |
| --- | --- |
| Prediction cycle / horizon / sampling step | 20 Hz / 5 s / 0.02 s |
| Collision threshold (centre to centre) | 4.0 m |
| Freshness timeout | 0.5 s (receive age) |
| Prediction age | Generation-time age, capped at 1.0 s |
| Advisory | Brake, or kerb-side shift ≤ 2.2 m, after a 0.25 s reaction time |
| Traffic side | LEFT (MATLAB `SafetyPathPlanner.TrafficSide`, QNX `V2V_TRAFFIC_SIDE`) |
| V2V message period | 100 ms |

## Verification status

See `CHANGELOG.md` for details.

**Done:**
- First live QNX run: 7,675 cycles, 0 missed releases, worst-case calculation 0.86 ms.
- Linux loopback tests of the final C code: delay compensation, sequence restart, STALE handling, and closed-loop avoidance when the advice is followed.

**Still to do before the demo:**
- Run the MATLAB test suite on this package.
- One live QNX run with the real-time-paced MATLAB.

## Limitations

- Advisory only; two vehicles only.
- QNX has no road map. Its kerb-side shift is capped at 2.2 m, and it never suggests the oncoming side.
- The threshold is measured centre to centre, so normal adjacent-lane passes can raise HIGH.
- The uncertainty pre-warning runs offline only.
- Timing evidence comes from a QNX virtual machine, not certified hardware.
