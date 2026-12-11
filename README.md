# V2V Blind-Curve Collision Warning and Safety Advisory System

### A QNX Neutrino RTOS-Based, Delay-Aware Vehicle-to-Vehicle Collision Prediction System

![Project](docs/image.png)

**Version:** 1.0.0  
**Hackathon:** BlackBerry QNX – QNX Global Developer Hackathon 2026  
**Category:** Automotive & Mobility  
**Target Platform:** QNX Neutrino RTOS 8.0 (x86_64 processor in VMware)  
**Host Platform:** Windows  
**Development Environment:** QNX Momentics IDE, MATLAB R2025b  
**Languages:** C, MATLAB  
**Communication:** UDP(User Datagram Protocol)  
**Scheduling:** POSIX Threads – SCHED_FIFO(First-In, First-Out)

---

## 1. Project Overview

Blind curves and hairpin bends create significant collision risks because approaching vehicles may remain hidden by road geometry, vegetation and other obstacles.

Vehicle-to-Vehicle (V2V) communication can provide early awareness of approaching vehicles. However, communication delays, packet loss and outdated vehicle-state information can affect collision prediction accuracy.

The **V2V Blind-Curve Collision Warning and Safety Advisory System** is a software prototype designed to predict potential vehicle conflicts by estimating future trajectories while compensating for communication delay.

The system integrates a MATLAB-based vehicle digital twin with a multi-threaded application running on QNX Neutrino RTOS 8.0.

MATLAB simulates the road environment, vehicle dynamics and V2V communication channel, while QNX performs real-time vehicle-state processing, trajectory prediction, collision assessment and safety advisory generation.

The application generates three warning states:

- **HIGH:** A potential collision is predicted.
- **CLEAR:** No collision condition is detected within the configured threshold.
- **STALE:** Vehicle-state information is outdated or unavailable.

When a HIGH warning is generated, the QNX application evaluates possible safety manoeuvres and recommends an appropriate advisory to the simulated driver.

The proposed architecture operates using V2V communication without requiring additional roadside infrastructure.

## 2. Key Features

- **Delay-aware collision prediction:** Compensates for the age of received vehicle-state information before predicting future positions.
- **CTRV trajectory prediction:** Uses the Constant Turn Rate and Velocity model to estimate future vehicle trajectories.
- **Real-time execution:** Performs collision prediction at 20 Hz using an absolute periodic schedule.
- **Multi-threaded architecture:** Separates communication, state estimation, collision prediction and warning management.
- **Communication robustness:** Handles packet validation, sequence checking, sender restarts and stale-message detection.
- **Safety advisory generation:** Evaluates five candidate manoeuvres for Vehicle A during a HIGH warning condition.
- **MATLAB digital twin:** Provides scenario generation, vehicle simulation, communication-channel modelling and visualisation.
- **Two operating modes:** Supports offline MATLAB simulation and QNX-connected real-time operation.

## 3. System Architecture

The system consists of two major software components communicating through UDP.

1. **MATLAB Digital Twin:** Simulates the road environment, vehicle dynamics and V2V communication channel.
2. **QNX Neutrino RTOS Application:** Processes received vehicle states, estimates message age, predicts trajectories and generates collision warnings and safety advisories.

### 3.1 Overall System Architecture

![System Block Diagram](docs/BlindCurve_V2V_System_Block_Diagram_v1.0.png)

The MATLAB digital twin provides vehicle-state information to QNX. The QNX application processes the received information and transmits collision warnings, safety advisories and trajectory diagnostics back to MATLAB.

### 3.2 UDP Communication Interface

| Direction | Port | Function |
|---|---:|---|
| MATLAB → QNX | 5000 | Vehicle-state information |
| MATLAB ↔ QNX | 5000 | Clock synchronisation |
| QNX → MATLAB | 5001 | Collision warnings and safety advisories |
| QNX → MATLAB | 5002 | CTRV prediction diagnostics |

**Vehicle-state message:**

```text
VEHICLE_A|VEHICLE_B,seq,x_m,y_m,
speed_mps,heading_deg,generation_time_ns
```

**Warning message:**

```text
V2V_WARNING,VEHICLE_A,VEHICLE_B,
HIGH|CLEAR|STALE,min_m,tcpa_s,ageA_s,ageB_s
```

**Safety advisory message:**

```text
V2V_SAFETY_PATH,VEHICLE_A,
BRAKE|LEFT|RIGHT,lat_shift_m,decel_mps2,min_m
```

The communication interface also implements a TIME_SYNC request-response exchange to map MATLAB simulation timestamps to the QNX clock domain.

## 4. QNX Real-Time Implementation

The QNX application is implemented in C using POSIX threads and real-time scheduling.

The application consists of four independent worker threads, each responsible for a specific stage of the collision-warning pipeline.

### 4.1 Multi-Threaded Architecture

| Thread | Priority | Responsibility |
|---|---:|---|
| Communication Thread | 25 | UDP reception, packet validation, timestamp processing and yaw-rate estimation |
| State Estimation Thread | 20 | Publishes updated vehicle states to the prediction module |
| Warning Management Thread | 15 | Processes prediction results and generates warning/advisory messages |
| CTRV Prediction Thread | 10 | Performs periodic trajectory prediction and collision assessment |

All four worker threads use `SCHED_FIFO` scheduling.

The application uses:

- `pthread_create()` for worker-thread creation.
- `pthread_cond_wait()` and condition variables for event-driven synchronisation.
- Mutex protection with priority inheritance for shared vehicle-state access.
- `clock_nanosleep()` with `CLOCK_MONOTONIC` and `TIMER_ABSTIME` for periodic prediction releases.
- Signal handling for controlled application shutdown.

The collision-prediction thread executes every 50 ms, corresponding to a 20 Hz prediction frequency.

### 4.2 QNX RTOS Architecture and Synchronisation

![QNX RTOS Architecture](docs/BlindCurve_V2V_RTOS_1_Architecture_and_Synchronisation_v1.0.png)

### 4.3 Thread Control Flow

![QNX Thread Control Flow](docs/BlindCurve_V2V_RTOS_2_Thread_Control_Flow_v1.0.png)

## 5. Collision Prediction Methodology

The QNX application follows a five-stage prediction pipeline.

### 5.1 Turn-Rate Estimation

Vehicle yaw rate is estimated using the change in heading between consecutive timestamped vehicle-state messages.

The heading difference is wrapped to the range of ±180°. Invalid timestamp intervals and excessive yaw rates are rejected.

### 5.2 Communication-Delay Compensation

Each received vehicle state contains a generation timestamp.

The application calculates the age of the received information and propagates the vehicle state forward before performing trajectory prediction.

Two time measurements are maintained:

- **Generation age:** Used for prediction compensation and capped at 1.0 second.
- **Receive age:** Used for freshness monitoring.

If either vehicle's receive age exceeds 500 ms, the application generates a STALE status.

### 5.3 CTRV Trajectory Prediction

The Constant Turn Rate and Velocity (CTRV) model estimates future vehicle positions using position, speed, heading and yaw rate.

For non-zero yaw rate:

x\left(t\right)=x_{0}+\frac{v}{\omega }\left[\sin{\left({\theta }_{0}+\omega t\right)}-{\sin{\theta }}_{0}\right]

y\left(t\right)=y_{0}-\frac{v}{\omega }\left[\cos{\left({\theta }_{0}+\omega t\right)}-{\cos{\theta }}_{0}\right]

A straight-line model is used when the yaw rate approaches zero.

### 5.4 Closest Point of Approach

The application evaluates predicted vehicle separation over a five-second horizon.

| Parameter | Value |
|---|---:|
| Prediction horizon | 5 seconds |
| Sampling interval | 0.02 seconds |
| Prediction samples | 251 |
| Refinement method | Golden-section search |
| Refinement iterations | 30 |

The algorithm identifies the minimum predicted separation and the corresponding Time to Closest Point of Approach (TCPA).

### 5.5 Warning and Safety Advisory

The warning-management module classifies prediction results as HIGH, CLEAR or STALE.

When a HIGH condition occurs, the application evaluates five possible manoeuvres for Vehicle A:

1. Brake in lane.
2. Kerb-side shift of 1.5 m with braking.
3. Kerb-side shift of 2.2 m with moderate braking.
4. Kerb-side shift of 2.2 m with firm braking.
5. Kerb-side shift of 2.2 m with hard braking.

Each manoeuvre begins after a 0.25-second reaction time and is evaluated against the predicted trajectory of Vehicle B.

Candidates exceeding the configured lateral-acceleration limit are rejected.

The selected advisory is transmitted to MATLAB for visualisation and simulated driver response.

The application is advisory-only. It does not issue actual steering or braking commands.

## 6. MATLAB Vehicle Digital Twin

The digital twin is developed using MATLAB R2025b.

It provides a simulated environment for evaluating vehicle interactions, communication conditions and collision-warning behaviour.

### 6.1 Main Modules

| MATLAB Component | Function |
|---|---|
| `V2VDigitalTwinApp.m` | Main interactive application |
| `CurvedRoadModel.m` | Sinusoidal, circular-arc and hairpin road geometries |
| `VehicleTwinPlant.m` | Ground-truth vehicle dynamics |
| `V2VChannelSimulator.m` | GPS noise, communication delay, jitter and packet loss |
| `TrajectoryPredictor.m` | Offline CV, CTRV and uncertainty-aware prediction |
| `SafetyPathPlanner.m` | Offline escape manoeuvre planning |
| `VirtualWarningResponse.m` | Simulated driver response |
| `QNXUdpBridge.m` | UDP communication and clock synchronisation |
| `DigitalTwinEvaluator.m` | Benchmarking, parameter sweeps and evaluation |
| `OfflineFleetSimulator.m` | Additional display-only vehicle simulation |

### 6.2 Operating Modes

**Offline MATLAB Mode**

In offline mode, trajectory prediction and safety-path planning execute within MATLAB.

This mode supports:
- Different road geometries.
- Vehicle-speed variation.
- Communication-delay and packet-loss experiments.
- CV, CTRV and uncertainty-aware model comparison.
- Safety-path planning and simulated driver response.

**QNX-Connected Mode**

In QNX-connected mode, MATLAB acts as the simulated environment while QNX performs vehicle-state processing, trajectory prediction and warning generation.

The digital twin displays:
- QNX warning status.
- Predicted minimum separation.
- Time to closest approach.
- QNX-predicted vehicle paths.
- Safety-path advisories.
- Simulation pacing and communication information.

The MATLAB simulated driver can follow the QNX-generated advisory.

## 7. Real-Time Scheduling and Performance

The QNX application uses a 50 ms periodic prediction schedule.

### Scheduling Timeline

![QNX Scheduling Timeline](docs/BlindCurve_V2V_RTOS_3_Scheduling_Timeline_v1.0.png)

Absolute-time scheduling using `CLOCK_MONOTONIC` and `TIMER_ABSTIME` prevents cumulative release-time drift.

### 7.1 First Live QNX VM Run

The first recorded live QNX virtual-machine run produced the following observations:

| Parameter | Observed Result |
|---|---:|
| Prediction cycles | 7,675 |
| Missed releases | 0 |
| Prediction period | 50 ms |
| Collision calculation – mean | 0.045 ms |
| Collision calculation – maximum | 0.859 ms |
| Maximum advisory planning time | 0.866 ms |
| Maximum release lateness | 25.2 ms |
| Malformed packets | 0 |
| Out-of-order packets | 0 |
| Future-timestamped packets | 0 |

These values represent measured observations from a QNX virtual-machine run. They are not worst-case execution-time guarantees.

## 8. Experimental Validation

The prototype includes software-based experiments to evaluate communication-delay compensation, warning generation, communication robustness and simulated collision avoidance.

### 8.1 Delay Compensation Experiment

A software loopback experiment was conducted using 300 ms communication delay.

| Configuration | TCPA Error |
|---|---:|
| Delay compensation enabled | Within 4 ms |
| Delay compensation disabled | 0.28 seconds late |

The results demonstrate the importance of compensating for message age before predicting future vehicle trajectories.

### 8.2 Closed-Loop Collision Avoidance

A simulated head-on collision scenario was evaluated under two conditions.

| Scenario | Minimum Centre-to-Centre Separation |
|---|---:|
| Driver ignores safety advisory | 0.08 m |
| Driver follows QNX advisory | 2.20 m |

The simulated collision was avoided when the MATLAB driver followed the safety advisory generated by QNX.

### 8.3 Communication Robustness Tests

The experimental programme includes:

- Communication-delay testing at 0, 100, 200, 300 and 400 ms.
- 20% packet-loss testing.
- One-second burst communication blackout.
- STALE detection and recovery.
- Sequence-number restart handling.
- HIGH and CLEAR warning transitions.

Results from earlier Constant Velocity experiments are distinguished from measurements of the final CTRV implementation.

## 9. Repository Structure

```text
V2V-Blind-Curve-Collision-Warning/
│
├── README.md
├── LICENSE
├── CHANGELOG.md
│
├── matlab_digital_twin/
│   ├── launch_twin.m
│   ├── V2VDigitalTwinApp.m
│   │
│   ├── src/
│   │   ├── CurvedRoadModel.m
│   │   ├── VehicleTwinPlant.m
│   │   ├── V2VChannelSimulator.m
│   │   ├── TrajectoryPredictor.m
│   │   ├── SafetyPathPlanner.m
│   │   ├── VirtualWarningResponse.m
│   │   ├── QNXUdpBridge.m
│   │   ├── DigitalTwinEvaluator.m
│   │   └── OfflineFleetSimulator.m
│   │
│   └── tests/
│       └── run_twin_verification.m
│
├── qnx_rtos/
│   ├── README.md
│   └── v2v_blind_curve_warning.c
│
├── docs/
│   ├── system_architecture.png
│   ├── qnx_rtos_architecture.png
│   ├── thread_control_flow.png
│   └── scheduling_timeline.png
│
└── Digital Twin Images

```

## 10. Build and Execution Instructions

### 10.1 Development Requirements

**QNX Target**

- QNX Neutrino RTOS 8.0.
- QNX Momentics IDE.
- Compatible QNX 8.0 Software Development Platform toolchain.
- x86_64 QNX virtual machine or another supported target.
- UDP networking enabled.

**MATLAB Host**

- MATLAB R2025b.
- Windows host environment.
- UDP communication capability.

### 10.2 MATLAB Verification

Open MATLAB R2025b and set the Current Folder to `matlab_digital_twin`.

Run the verification suite:

```matlab
run('tests/run_twin_verification.m')
```

The expected final output is:

```text
ALL V2V DIGITAL TWIN CHECKS PASSED
```

**Verification status:** This test suite must be executed on the final package before claiming that all MATLAB checks have passed.

### 10.3 MATLAB Offline Demonstration

Launch the application:

```matlab
launch_twin
```

1. Open Scenario Builder.
2. Select the road geometry and vehicle parameters.
3. Select Offline Simulation.
4. Click Run Scenario.
5. Enable Driver Follows Advisory on A to observe the simulated avoidance manoeuvre.

### 10.4 QNX Application Build

1. Open QNX Momentics IDE.
2. Create a QNX C project targeting QNX 8.0.
3. Configure the project for the target architecture, such as x86_64 for the VM.
4. Add `v2v_blind_curve_warning.c` as the source file.
5. Link the math library (`m`) and socket library (`socket`) if required by the selected SDP.
6. Build the executable.
7. Deploy the executable to the QNX target.

### 10.5 QNX Application Execution

Configure the MATLAB host IP address as seen from the QNX virtual machine:

```sh
export V2V_OUTPUT_HOST=192.168.93.1
```

Run the application:

```sh
./v2v_blind_curve_warning
```

The application runs until Ctrl+C by default.

Optional execution settings:

```sh
V2V_RUN_SECONDS=120 ./v2v_blind_curve_warning

V2V_DELAY_COMP=0 ./v2v_blind_curve_warning

V2V_ADVISORY=0 ./v2v_blind_curve_warning

V2V_TRAFFIC_SIDE=RIGHT ./v2v_blind_curve_warning
```

### 10.6 QNX-Connected MATLAB Demonstration

1. Start the QNX application on the QNX VM.
2. Launch the MATLAB digital twin.
3. Select QNX VM sender as the operating mode.
4. Configure the QNX IP address and UDP port 5000.
5. Start the scenario.
6. Verify clock synchronisation and simulation pacing.
7. Observe QNX CLEAR and HIGH warning transitions.
8. Enable the simulated driver response to observe the QNX advisory.
9. Export the live log using Export Live Log (CSV).

For additional QNX configuration and runtime settings, refer to [`qnx_rtos/README.md`](qnx_rtos/README.md).

## 11. Verification Status

### Completed

- MATLAB digital-twin and QNX source-code integration in the v1.0.0 package.
- QNX C source compilation using GCC 13 on Linux.
- QNX virtual-machine timing experiment: 7,675 cycles and zero missed releases.
- Linux loopback tests using the actual QNX application binary and a Python communication stand-in.
- Sequence restart, packet-order validation and future-timestamp handling checks.
- Delay-compensation comparison at 300 ms.
- Simulated closed-loop collision avoidance when the driver follows the advisory.



## 12. Future Development

The planned development priorities include:

1. Integrating uncertainty-aware collision prediction into QNX.
2. Implementing Kalman or Unscented Kalman filtering for vehicle-state estimation.
3. Introducing road geometry and lane-boundary constraints into safety advisory planning.
4. Implementing vehicle-dimension-aware collision assessment.
5. Extending the architecture to multiple vehicles.
6. Validating execution timing on embedded QNX hardware.
7. Integrating V2V communication hardware such as DSRC or C-V2X.
8. Exploring hardware-in-the-loop testing and automotive ECU integration.

## 13. Project Contribution

The project demonstrates the integration of vehicle digital-twin simulation, real-time operating-system concepts, communication-delay compensation and trajectory-based collision prediction.

Its primary contribution is a QNX-based V2V collision-warning prototype that evaluates future vehicle conflicts using timestamp-aware vehicle-state information rather than relying solely on the latest received positions.

The system provides a software foundation for further research into reliable V2V collision warning under limited visibility and imperfect communication conditions.

## 14. Acknowledgements and Licence

Developed as an independent project for the **BlackBerry QNX – QNX Global Developer Hackathon 2026**.

**Category:** Automotive & Mobility

**Author:** Visham Kumar V

**Licence:** See the repository's `LICENSE` file.

## 15. References

### 1. Research Papers

1. P. Gupta, S. Gupta, T. Prakash, R. S. Baoni, and A. Grover, "A LoRa-Based V2I System for Collision Warning At Blind-Turn," *IEEE Sensors Letters*, vol. 10, no. 4, 2026. DOI: [10.1109/LSENS.2026.3667266](https://doi.org/10.1109/LSENS.2026.3667266).

2. V. Srinivasan and K. A. Redmill, "Uncertainty-Aware Model Predictive Control for Cooperative Driving," *2026 IEEE Vehicular Networking Conference (VNC)*, 2026. DOI: [10.1109/VNC69225.2026.11629158](https://doi.org/10.1109/VNC69225.2026.11629158).

3. R. Thumma and A. Aleem, "IoT-Enabled Ultrasonic Sensing and Bidirectional Alert System for Blind-Curve Accident Prevention," *IEEE Sensors Journal*, vol. 26, no. 6, pp. 9188–9197, 2026. DOI: [10.1109/JSEN.2026.3660961](https://doi.org/10.1109/JSEN.2026.3660961).

4. "An Adaptive System for Two-Lane Overtaking Warning Integrating Visual Perception and Field-of-View Sharing," *2026 7th International Conference on Computer Vision, Image and Deep Learning (CVIDL)*, 2026. DOI: [10.1109/CVIDL70130.2026.11638015](https://doi.org/10.1109/CVIDL70130.2026.11638015).

5. "Trajectory Prediction for Autonomous Driving: Progress, Limitations, and Future Directions," *arXiv preprint*, 2025. arXiv: [2503.03262](https://arxiv.org/abs/2503.03262).

6. "Vehicle Trajectory Prediction via Neural Fusion of Multiple EKF-Based Trajectory Candidates," *arXiv preprint*, 2026. arXiv: [2609.19813](https://arxiv.org/abs/2609.19813).

7. "Multi-Modal Conformal Prediction Regions with Simple Structures by Optimizing Convex Shape Templates," *arXiv preprint*, 2023. arXiv: [2312.07434](https://arxiv.org/abs/2312.07434).

8. "A Two-Stage Data Association Approach for 3D Multi-Object Tracking," *arXiv preprint*, 2021. arXiv: [2101.08684](https://arxiv.org/abs/2101.08684).

9. D. I. Leon Cachott, C. Assi, M. J. Khabbaz, F. De Rango, et al., "V2V-Enhanced Collision Risk Prediction Beyond the Sensing Horizon Using Prefix-Based Temporal Modeling," *engrXiv preprint*, 2026. DOI: [10.31224/7438](https://doi.org/10.31224/7438).

### 2. Technical Documentation

1. [BlackBerry QNX – QNX Neutrino RTOS Documentation](https://www.qnx.com/developers/docs/).
2. [MathWorks – MATLAB Documentation](https://www.mathworks.com/help/matlab/).
3. [MathWorks – UDP Communication Documentation](https://www.mathworks.com/help/instrument/udp-interface.html).

### 3. Development Platform

- QNX Neutrino RTOS 8.0
- QNX Momentics IDE
- VMware Workstation Pro
- MATLAB R2025b
- C programming language
- UDP socket communication

---

**Disclaimer:** This project is intended for research and demonstration purposes. It is not a certified automotive safety system and must not be used as a substitute for production vehicle safety systems.
