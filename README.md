# Adaptive Division of Labor in a Two-Stage Robotarium Relay Transportation Swarm

A decentralized multi-robot transportation system developed using MATLAB and the Georgia Tech Robotarium simulator. This project investigates adaptive division of labor, response-threshold-based task allocation, and queue-regulated coordination in a 12-robot warehouse transportation swarm.

The system implements a two-stage bucket-brigade transportation architecture in which autonomous robots dynamically allocate themselves between pickup-to-relay and relay-to-depot operations. By incorporating local queue information, group-size feedback, and adaptive response thresholds, the controller enables robots to adjust their operational roles as demand, processing times, and fleet availability change.

---

## 1. Project Overview

Warehouse transportation systems frequently involve multiple interconnected stages, where packages must pass through intermediate stations before reaching their final destinations.

A fixed allocation of robots between transportation stages can result in workload imbalance: one stage may become a bottleneck while robots assigned to another stage remain underutilized.

This project explores a decentralized alternative using **response-threshold-based division of labor**.

Twelve autonomous robots operate within a simulated warehouse environment consisting of:

- **Pickup Zone:** Generates incoming packages.
- **Relay Hub:** Intermediate package transfer location connecting the two transportation stages.
- **Depot:** Final package delivery and unloading destination.
- **Staging Area:** Designated positions for robots temporarily resting.
- **Maintenance Area:** Designated location for simulated failed robots.

### Two-Stage Transportation Architecture

**Stage A – Pickup to Relay**

Robots collect packages from the pickup zone and transport them to the intermediate relay hub.

**Stage B – Relay to Depot**

Robots retrieve packages from the relay hub and transport them to the final depot.

The relay queue acts as a coupling mechanism between both stages. An increasing relay queue indicates that Stage B may be constrained, while an increasing pickup queue indicates growing demand on Stage A.

Rather than relying on permanently assigned roles, robots independently evaluate which stage to serve after completing a delivery.

---

## 2. Decentralized Division of Labor

The central contribution of this project is a response-threshold-based task allocation mechanism inspired by biological division of labor in insect colonies and self-balancing bucket-brigade production systems.

Each robot independently evaluates the two transportation stages using locally available queue and group-size information.

### Response Threshold Mechanism

For a robot considering joining stage \(k\), the stimulus is calculated as:

\[
x_k = \frac{q_k}{n_k+1}
\]

Where:

- \(q_k\): Number of packages waiting for stage \(k\).
- \(n_k\): Number of robots already committed to stage \(k\).
- \(x_k\): Effective workload stimulus per prospective robot.

The robot accepts a task with probability:

\[
P_k = \frac{x_k^2}{x_k^2+\theta_k^2}
\]

Where \(\theta_k\) represents the robot's response threshold for that stage.

This mechanism incorporates group-size feedback: as more robots commit to a stage, its workload stimulus per robot decreases, reducing the likelihood of further recruitment.

### Adaptive Threshold Learning

After completing a delivery, a robot reinforces the stage it just served while increasing its threshold for the alternative stage.

The implementation updates thresholds using:

\[
\theta_j \leftarrow \min(\theta_{\max},\theta_j+\Delta\theta_{\text{up}})
\]

For the completed stage \(k\):

\[
\theta_k \leftarrow
\max(\theta_{\min},\theta_k-\Delta\theta_{\text{down}})
\]

This introduces mild specialization while retaining the ability to switch roles when operational conditions change.

The allocation mechanism is decentralized: robots use queue lengths, committed group sizes, and their individual response thresholds rather than relying on a central optimization controller to assign every task.

---

## 3. Mathematical Modeling and Capacity Analysis

The project develops a mathematical model to investigate optimal robot distribution across the two transportation stages.

Let:

- \(n_A\): Number of robots assigned to Stage A.
- \(n_B\): Number of robots assigned to Stage B.
- \(T_A\): Mean Stage A service-cycle time.
- \(T_B\): Mean Stage B service-cycle time.
- \(W\): Total number of available robots.

The transportation throughput is constrained by the slower of the two stages:

\[
R = \min\left(\frac{n_A}{T_A},
\frac{n_B}{T_B}\right)
\]

Subject to:

\[
n_A+n_B=W
\]

The throughput-maximizing fixed allocation balances the processing rates:

\[
\frac{n_A}{T_A}=\frac{n_B}{T_B}
\]

Therefore:

\[
\boxed{\frac{n_A^*}{n_B^*}=\frac{T_A}{T_B}}
\]

The corresponding ideal allocation is:

\[
n_A^*=\frac{WT_A}{T_A+T_B}
\]

\[
n_B^*=\frac{WT_B}{T_A+T_B}
\]

The maximum idealized throughput is:

\[
R^*=\frac{W}{T_A+T_B}
\]

This analysis demonstrates why a fixed equal split may become inefficient when transportation stages have different service times.

### Queue-Regulated Role Switching

The project also develops a stylized fluid interpretation of the relay queue.

The relay queue provides feedback between the two stages, motivating the self-balancing behavior of a bucket-brigade transportation system.

The analysis examines how queue-regulated role switching can move the allocation toward the throughput-maximizing split under idealized assumptions.

This fluid-model analysis provides theoretical motivation for the decentralized controller; it is not a formal stability proof of the complete stochastic Robotarium implementation.

---

## 4. Robot Navigation and Safety Control

The robots operate using unicycle dynamics within the Robotarium simulation environment.

### Potential-Field Navigation

A fixed-target navigation field guides each robot toward its assigned loading, unloading, staging, or maintenance location.

The navigation function is:

\[
f(e)=\sqrt{1+\left(\frac{\|e\|}{\rho}\right)^2}-1
\]

Where:

- \(e\): Position error between the robot's control point and target.
- \(\rho\): Navigation field parameter.

The commanded single-integrator velocity follows the negative gradient of the navigation function.

A Lyapunov-based analysis establishes convergence to a fixed target for the unmodified projected navigation field.

### Unicycle Control Mapping

The single-integrator velocity commands are converted into forward and angular velocity commands using the standard single-integrator-to-unicycle mapping.

A control-point projection distance is used to accommodate the nonholonomic unicycle robot model.

### Barrier-Certificate Safety Layer

The velocity commands are passed through a unicycle barrier certificate with arena-boundary constraints.

The safety layer is intended to maintain robot separation and prevent collisions with workspace boundaries.

**Important:** The navigation convergence analysis applies before barrier-certificate modifications. It does not establish convergence or collision-free operation for the complete constrained stochastic simulation.

---

## 5. Finite-State Machine

Each robot operates through a finite-state machine governing its transportation lifecycle.

| State | Description |
|---|---|
| IDLE | Robot is available and resting in the staging area. |
| GOLOAD | Robot navigates to an available loading slot. |
| WAIT | Robot waits for a package to become available. |
| LOAD | Robot performs package loading. |
| GODROP | Robot transports the package to its designated drop location. |
| UNLOAD | Robot performs package unloading. |
| DEAD | Robot is removed from active service following a simulated failure. |

The task allocation process is evaluated at a frequency of 1 Hz.

Practical safeguards include:

- Slot occupancy tracking to prevent multiple robots from targeting the same slot.
- Release of task commitments after excessive package waiting.
- Slot reassignment when a robot exceeds the travel timeout.
- Waiting and retrying when all drop slots are occupied.
- Maintenance-area routing for simulated failed robots.

---

## 6. Simulation Configuration

The implementation uses 12 robots in a 3.2 × 2.0 m Robotarium workspace.

### Core Parameters

| Parameter | Value |
|---|---:|
| Number of robots | 12 |
| Simulation duration | 400 seconds |
| Number of phases | 4 |
| Duration per phase | 100 seconds |
| Random seed | 7 |
| Queue capacity | 30 packages |
| Loading time | 1.5 seconds |
| Relay unloading time | 1.5 seconds |
| Initial depot unloading time | 1.5 seconds |
| Navigation parameter (\(\rho\)) | 0.25 m |
| Maximum velocity | 0.10 m/s |
| Control-point projection distance | 0.04 m |
| Barrier safety radius | 0.17 m |
| Role evaluation frequency | 1 Hz |
| Initial response threshold | 1.5 |

### Disturbance Schedule

The simulation consists of four operational phases:

| Phase | Time | Arrival Rate (packages/s) | Depot Unloading | Event |
|---|---|---:|---:|---|
| 1 | 0–100 s | 0.06 | 1.5 s | Baseline |
| 2 | 100–200 s | 0.10 | 1.5 s | Increased demand |
| 3 | 200–300 s | 0.11 | 15 s | Depot bottleneck |
| 4 | 300–400 s | 0.07 | 15 s | Two robot failures |

Robots 3 and 8 are removed from active service at 300 seconds and routed to the maintenance area.

These disturbances are designed to investigate the response of the allocation mechanism to changing demand, downstream processing constraints, and reduced fleet availability.

---

## 7. Allocation Strategies

The MATLAB implementation supports three task allocation modes.

### 1. Response Threshold (Proposed Controller)

Robots probabilistically select transportation stages using queue-based stimulus, group-size feedback, and adaptive response thresholds.

### 2. Static Allocation (Baseline)

Robots are permanently divided into two groups:

- Odd-numbered robots serve Stage A.
- Even-numbered robots serve Stage B.

This establishes a fixed 50/50 fleet allocation.

### 3. Greedy Allocation (Baseline)

Each free robot selects the transportation stage with the longest waiting queue, without accounting for the number of robots already committed to that stage.

All three modes share the same navigation layer, workspace configuration, and task timing.

Although all three modes are implemented in the MATLAB source code, the documented experimental results in this project are from a single threshold-mode run. Comparative performance superiority over static or greedy allocation has not been established.

---

## 8. Simulation Results

The supplied Robotarium screenshots document one 400-second threshold-mode simulation using the default random seed.

### Observed Results

| Metric | Observed Result |
|---|---:|
| Total simulation time | 400 seconds |
| Total packages delivered | 18 |
| Pickup queue maximum | Approximately 5 packages |
| Relay queue maximum | Approximately 6 packages |
| Visible queue range | 0–6 packages |
| Final pickup queue | 0 packages |
| Final relay queue | 2 packages |
| Final Stage A committed robots | 1 |
| Final Stage B committed robots | 7 |

The screenshots show that committed robot group sizes change across the four operational phases.

Notable observations include:

- Both transportation groups gradually become populated as packages enter the system.
- Stage B experiences periods without committed robots when the relay queue is empty.
- During the depot slowdown, Stage B attracts additional robot commitments.
- After the simulated failures, the allocation continues to change as the remaining robots respond to queue conditions.
- A total of 18 packages reach the depot during the documented 400-second run.

The visible queues remain between 0 and 6 packages in the supplied screenshots.

These observations support the operation of dynamic, queue-coupled role allocation under changing conditions. They do not establish optimal allocation, comparative superiority, or formal robustness guarantees.

### Suggested Figures

Add the following figures to the repository to make the results easier to interpret:

1. **Robotarium Environment:** Workspace containing pickup, relay, depot, staging, and maintenance zones.
2. **Finite-State Machine:** Robot task lifecycle and state transitions.
3. **Role Allocation:** Stage A and Stage B committed robot counts over time, alongside required group sizes.
4. **Queue Dynamics:** Pickup and relay queue lengths over the simulation.
5. **Cumulative Deliveries:** Number of packages delivered to the depot over time.
6. **Final Arena State:** Robot positions and operational status at the end of the simulation.

---

## 9. Repository Structure

```text
MAE598-Robotarium-Relay/
│
├── transportDolRobotarium1.m
│
├── robotarium_video.mp4
│
├── results/
│   ├── role_allocation.png
│   ├── queue_dynamics.png
│   ├── cumulative_deliveries.png
│   └── final_arena_state.png
│
├── docs/
│   └── MAE598_Final_Report.pdf
│
└── README.md
```

*Update the directory structure to match the files actually committed to the repository.*

---

## 10. Installation and Execution

### Prerequisites

- MATLAB
- Georgia Tech Robotarium MATLAB Simulator
- MATLAB Optimization Toolbox (`quadprog` dependency used by the Robotarium examples)

### Setup

1. Download or clone the official Robotarium MATLAB simulator repository.
2. Open the simulator directory in MATLAB.
3. Run the Robotarium initialization script:

```matlab
init
```

4. Place `transportDolRobotarium1.m` inside the simulator directory.
5. Run the project:

```matlab
transportDolRobotarium1
```

### Configuring Allocation Modes

The simulation defaults to threshold-based allocation.

The allocation mode can be changed before execution:

```matlab
MODE = 'threshold';  % Proposed controller
% MODE = 'static';   % Fixed 50/50 allocation
% MODE = 'greedy';   % Longest-queue allocation

transportDolRobotarium1
```

Additional configurable parameters include:

```matlab
SHOW_FIG = true;
MAKE_PLOTS = true;
PHASE_LEN = 100;
SEED = 7;
SAVE_FIGS = true;
```

Set `SAVE_FIGS = true` to export the generated analysis plots into the `robotarium_figures` directory.

---

## 11. Limitations and Future Work

The current project provides a controller implementation, analytical models, and screenshot-based evidence from one threshold-mode simulation.

The following limitations remain:

- Only one threshold-mode run is documented in the final report.
- Matched-seed comparisons against static and greedy allocation are still required.
- Raw execution logs and formal Robotarium debug diagnostics were not available for the reported results.
- Comparative throughput, queue-delay, and cycle-time improvements have not been established.
- The fluid-model analysis does not prove stability of the complete stochastic implementation.
- The response thresholds and demand parameters have not been systematically optimized.

### Potential Extensions

- Conduct controlled experiments comparing threshold, static, and greedy allocation under identical random seeds.
- Introduce hysteresis or minimum dwell times to reduce synchronized role switching.
- Investigate feed-forward recruitment using estimated package arrival rates.
- Explore reinforcement learning for adaptive response-threshold tuning.
- Extend the system to heterogeneous robot fleets.
- Investigate decentralized coordination under more complex warehouse layouts and transportation networks.

---

## 12. References

1. E. Bonabeau, G. Theraulaz, and J.-L. Deneubourg, "Quantitative study of the fixed threshold model for the regulation of division of labour in insect societies," *Proceedings of the Royal Society B*, vol. 263, 1996.

2. B. P. Gerkey and M. J. Matarić, "A formal analysis and taxonomy of task allocation in multi-robot systems," *The International Journal of Robotics Research*, vol. 23, no. 9, pp. 939–954, 2004.

3. M. J. B. Krieger, J.-B. Billeter, and L. Keller, "Ant-like task allocation and recruitment in cooperative robots," *Nature*, vol. 406, pp. 992–995, 2000.

4. J. J. Bartholdi III and D. D. Eisenstein, "A production line that balances itself," *Operations Research*, vol. 44, no. 1, 1996.

5. P. R. Wurman, R. D'Andrea, and M. Mountz, "Coordinating hundreds of cooperative, autonomous vehicles in warehouses," *AI Magazine*, vol. 29, no. 1, 2008.

6. D. Pickem et al., "The Robotarium: A remotely accessible swarm robotics research testbed," *IEEE International Conference on Robotics and Automation (ICRA)*, 2017.

7. L. Wang, A. D. Ames, and M. Egerstedt, "Safety barrier certificates for collision-free multirobot systems," *IEEE Transactions on Robotics*, vol. 33, no. 3, pp. 661–674, 2017.

8. H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice Hall, 2002.

---

## Project Information

**Course:** MAE 598 – Advanced Robotics / Advanced Topics in Robotics  
**Institution:** Arizona State University  
**Instructor:** Prof. Spring Berman  
**Project:** Adaptive Division of Labor in a Two-Stage Robotarium Relay Transportation Swarm  
**Implementation:** MATLAB and Georgia Tech Robotarium

Youtube Video: https://youtu.be/ILIz_-yTmIk
