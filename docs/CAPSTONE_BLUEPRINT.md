# Autonomous Delivery Robot Capstone: Master Engineering Blueprint

> **Course:** Collective Robotics / Autonomous Mobile Robots (VGU, Winter Semester 2026/27)  
> **Lecturer:** Prof. Dr. Javad Ghofrani · **TA:** Tran Hai Duong  
> **Timeline:** Mon 28 Dec 2026 → Live Demo Mon 4 Jan 2027 (Afternoon, 10 min/team)  
> **Team:** 2 Students (Person A + Person B) · **Code Standard:** Clean OOP, DRY, 100% from scratch  

---

## 1. Executive Summary & Hard Rules

We are building a **2D autonomous delivery robot simulation from scratch** in which a differential-drive robot navigates from Start $S$ to Goal $G$ inside a building with **known walls** and **seeded unknown random obstacles**.

### Non-Negotiable Constraints (Brief + Lab Notes)
1. **Zero robotics libraries:** No ROS, no Gazebo, no SLAM libraries, no engine pathfinding/navigation libraries (`networkx`, `pathfinding`, `shapely`, `scipy.spatial` are NOT used). Only `pygame-ce` (rendering/UI loop) and `numpy` (grid arrays & small matrix math) are allowed.
2. **Physical units everywhere (`m`, `s`, `rad`):** Every physics update, sensor ray, occupancy grid coordinate, velocity (`m/s`), and wheel speed (`rad/s`) uses SI units. Conversion to screen pixels happens **exclusively inside `PygameRenderer`**.
3. **Strict World / Belief Separation:** `TrueWorld` is used **only** to step physical motion and cast ground-truth range rays. `RobotAgent` **never** holds a reference to `TrueWorld`; it receives only noisy `EncoderReading` and noisy `ScanReading` each tick and plans **strictly** on its own `OccupancyGrid` and estimated `Pose`.
4. **Realistic Noise (Not Pure Exact Math):** Wheel encoders carry speed-scaled Gaussian random noise plus a configurable small systematic bias (Lecture 2 Slide 38 & Lecture 8). Range rays also carry Gaussian range noise. Both **true pose** and **estimated pose** are drawn simultaneously so drift is visually undeniable.
5. **Show the Seed & One Failure Mode:** The random seed is always displayed on screen (and editable/selectable for the TA). Live noise/mode toggles let us deliberately demonstrate a drift-induced failure and explain *why the robot's action followed logically from its mistaken belief*.
6. **Build Simply First, Then Upgrade:** Wavefront (BFS) is our rock-solid primary planner (easy to hand-type, complete, optimal in grid steps); 8-connected A\* is a toggleable second mode behind the exact same `Planner` ABC. Core scope is **R1–R4 (Lectures 1–6)**; Lectures 7–8 (Particle Filter / EKF landmark correction) are strictly optional **Phase 5** only if R1–R4 are finished early.

---

## 2. Environment & Minimal Library Stack

| Component | Choice | Role (Strict Boundary) | Why Stable & Appropriate |
|---|---|---|---|
| **Python** | `3.12` | Core language | Installed locally; fast, clean type hints (`dataclass`, `Protocol`/`ABC`, `|` unions). |
| **Env Manager** | `uv` | Lockfile + virtualenv | Single-command reproducible setup across macOS & Windows (`uv sync`); generates standard `pyproject.toml`. |
| **Rendering / Loop** | `pygame-ce >= 2.5` | Window, 2D drawing, keyboard/HUD only | Community Edition drop-in for Pygame with fast prebuilt wheels for macOS Apple Silicon + Python 3.12. **Never used for physics or pathfinding.** |
| **Array Math** | `numpy >= 2.0` | 2D occupancy grid array (`float32`), small vectors/matrices | Explicitly approved by brief (*"numpy is fine"*). Keeps log-odds grid & inflation clean while all robotics algorithms remain 100% manual. |
| **Testing** | `pytest >= 8.0` | Automated unit tests for R1–R4 | Verifies kinematics, drift, Bresenham ray-tracing, log-odds updates, Wavefront & A\* without launching a window. |

### Project Initialization (Day 1, 5 Minutes)
```bash
uv init capstone-robot --python 3.12
cd capstone-robot
uv add pygame-ce numpy
uv add --dev pytest
```

---

## 3. Visual Architecture Diagrams (`/diagram-design`)

Open any of these self-contained HTML diagrams directly in a browser:

1. **[01-tick-architecture.html](./diagrams/01-tick-architecture.html):** *1-Tick Sense-Plan-Act Architecture & True World vs. Robot Belief Boundary* (use this to walk the TA through Demo step `b`).
2. **[02-start-to-end-flowchart.html](./diagrams/02-start-to-end-flowchart.html):** *Start-to-End Autonomous Delivery Flowchart* (complete runtime control flow from seed init through sensing, mapping, replanning, driving, and terminal outcomes).
3. **[03a-uml-robot-belief-classes.html](./diagrams/03a-uml-robot-belief-classes.html):** *UML Class Diagram (1/2): Robot Brain & Planning Classes* (`RobotAgent`, `EncoderOdometry`, `Controller` ABC `C6`, `SpinAndGoController`, `LookaheadController`, `OccupancyGrid`, `Planner` ABC `C4`, `WavefrontPlanner`, `AStarPlanner`).
4. **[03b-uml-world-sim-classes.html](./diagrams/03b-uml-world-sim-classes.html):** *UML Class Diagram (2/2): World, Kinematics, Sensors & UI Classes* (`SimulationEngine`, `TrueWorld`, `WorldQuery` `C2`, `EncoderSensor`, `RangeSensor`, `DifferentialDriveModel` `C1`, `PygameRenderer` `C5`).
5. **[04-two-person-phase-swimlane.html](./diagrams/04-two-person-phase-swimlane.html):** *Balanced 2-Person Roadmap & Conversation Checkpoints* (`CONV 1` through `CONV 5`).
6. **[05-git-branch-strategy.html](./diagrams/05-git-branch-strategy.html):** *2-Person Git Branch Strategy* (short-lived feature branches & tagged gates).
7. **[06-task-dependency-graph.html](./diagrams/06-task-dependency-graph.html):** *Unified Task Dependency Graph & A <-> B Sync Checkpoints* (all cross-person dependencies and Day-1 contract mocks in one view).

---

## 4. Slide-to-Project Knowledge Matrix (Lectures 1–6 Core + 7–8 Stretch)

| Lecture | Key Concepts & Equations from Slides | Capstone Requirement & Module |
|---|---|---|
| **Lec 1** (`VGU_CollRob1`) | **Sense-Plan-Act Cycle** (Slide 22); Interoceptive vs. Exteroceptive sensors (Slide 24); Closed-loop control (Slide 25); Autonomy vs. Automation (Slide 20); Moving to a goal, avoiding obstacles, mapping, localisation challenges (Slides 32–35). | `SimulationEngine.tick(dt)` & `RobotAgent.step(...)` architecture. |
| **Lec 2** (`VGU_CollRob2`) | **Probabilistic Belief** (Slide 11); **Proprioceptive** (wheel encoders, Slide 19) vs. **Exteroceptive active** (2D Lidar range rays, Slide 26); **Accuracy vs. Precision** (Slide 37); **Systematic Errors** (fixed offset/bias) vs. **Random Errors** (Gaussian $\mathcal{N}(0,\sigma^2)$, Slide 38); Failure conditions (Slide 43). | `EncoderSensor` (speed-scaled Gaussian + systematic wheel bias) & `RangeSensor` (multi-ray lidar + Gaussian range noise + max-range cutoff). |
| **Lec 3** (`VGU_CollRob3`) | **Wheeled Locomotion**: Standard fixed wheel 2-DoF non-holonomic constraint (no sideways motion, Slide 21); Differential drive with two active fixed wheels + 1 passive caster/ball (simplest statically stable setup, Slides 22, 24–28). Passive caster adds no kinematic constraint (Lec 4 Slide 33), so it needs 0 lines of physics code (optional dot in renderer). | `RobotConfig` (`wheel_radius r`, `half_axle l`, `body_radius R`, `max_wheel_speed`). |
| **Lec 4** (`VGU_CollRob4`) | **Global Pose** $p = [x, y, \theta]^T$ and Rotation Matrix $R(\theta)$ (Slide 15); **Differential Drive Forward Kinematics** (Slides 17–21): $v = \frac{r}{2}(\dot{\varphi}_R + \dot{\varphi}_L)$, $\omega = \frac{r}{2l}(\dot{\varphi}_R - \dot{\varphi}_L)$, $\dot{x}=v\cos\theta$, $\dot{y}=v\sin\theta$, $\dot{\theta}=\omega$; **Inverse Kinematics**: $\dot{\varphi}_R = \frac{v + l\omega}{r}$, $\dot{\varphi}_L = \frac{v - l\omega}{r}$; ICR (Slide 20, 36); Non-holonomic sliding constraint (Slide 28, 41). | `DifferentialDriveModel` (`forward_step`, `inverse_kinematics`) used identically by both `TrueWorld` (physics) and `EncoderOdometry` (DRY!). |
| **Lec 5** (`VGU_CollRob5`) | **Metric Maps: 2D Occupancy Grid** (Slide 17): $(r, w, h, o_x, o_y, OC)$ with $OC_{i,j} \in [0, 1]$; Discretisation trade-off (Lec 2 Slide 33); Global static walls vs. local dynamic obstacle updates (Slide 10); Uncertainty representation (Slide 9). | `OccupancyGrid` (log-odds matrix converted to $OC \in [0,1]$, thresholded to `UNKNOWN / FREE / OCCUPIED`, Bresenham ray-marking). |
| **Lec 6** (`VGU_CollRob6`) | **Soundness & Completeness** (Slide 15); **Configuration Space (C-space)** obstacle enlargement by robot body radius (Slide 16); **Wavefront Algorithm** (BFS from goal to start, Slides 21–22); **A\* Search** $f(n)=g(n)+h(n)$ with admissible heuristic (Slide 20); Replanning & real-time latency separation (Slide 50). | `C-space inflation` inside `OccupancyGrid.planning_grid()`, `WavefrontPlanner` (Mode 1), `AStarPlanner` (Mode 2), `Controller` (`SpinAndGoController` Mode 1 default / `LookaheadController` Mode 2) + replan trigger. |
| **Lec 7–8** *(Optional Phase 5)* | **Recursive Bayes Filter** (Prediction + Measurement update); **EKF** (Lec 7 Slides 36–37) or **Monte Carlo / Particle Filter** (Lec 8 Slides 20–30) with known wall landmarks. | Optional `LandmarkLocalizer` ABC plugged into `RobotAgent` ONLY after R1–R4 pass all tests. |

---

## 5. Clean OOP & DRY Package Architecture

Every single formula exists in **one** place (DRY). For example, `DifferentialDriveModel.integrate_pose(pose, wl, wr, dt)` is called by **both** `TrueWorld` (with true wheel speeds) and `EncoderOdometry` (with noisy encoder speeds), with zero duplicated kinematics math!

```text
capstone-robot/
├── pyproject.toml                  # uv project (pygame-ce, numpy, pytest)
├── main.py                         # SHARED: Thin entry point wiring Config → Engine → PygameRenderer
├── src/
│   ├── core/                       # SHARED CONTRACTS (S0 / CONV 1: both teammates co-author)
│   │   ├── types.py                # C0 & C5 DTOs: Pose, Rectangle, Cell, WheelCommand, EncoderReading, BeamReading, ScanReading, BuildingMap, SimSnapshot
│   │   ├── config.py               # C0 Configs: SimConfig, RobotConfig, NoiseConfig, GridConfig, PlannerMode, ControllerMode (all SI units)
│   │   └── interfaces.py           # C2 WorldQuery Protocol, C4 Planner ABC & C6 Controller ABC
│   ├── motion/                     # PERSON A (R1 + R2): Kinematics, Encoders, Odometry & Control
│   │   ├── kinematics.py           # A1: DifferentialDriveModel (DRY FK + IK + speed scaling + angle wrapping, C1)
│   │   ├── encoder_sensor.py       # A3: Noisy wheel encoder simulator (bias + speed-scaled Gaussian + slip)
│   │   ├── odometry.py             # A5: EncoderOdometry dead-reckoning estimator (R2, reuses A1)
│   │   └── controller.py           # A6: SpinAndGoController (Mode 1 default) & LookaheadController (Mode 2) implementing C6 (R1+R4, uses C4 path)
│   ├── world/                      # PERSON A (Sim Part 1): Ground Truth World & Maps
│   │   ├── maps.py                 # A2: BuildingMap presets + seeded random obstacle generator
│   │   └── true_world.py           # A4: TrueWorld physics step + circle-vs-rect collision (implements C2)
│   ├── perception/                 # PERSON B (R3): Range Sensor & Occupancy Grid
│   │   ├── range_sensor.py         # B1: 2D multi-ray analytic ray-caster + Gaussian range noise (reads C2)
│   │   └── occupancy_grid.py       # B2+B4: Log-odds OC matrix, 3 states, Bresenham, C-space inflation (C3)
│   ├── planning/                   # PERSON B (R4): Global Path Planners & Replanning
│   │   ├── wavefront.py            # B5 Mode 1 (Primary): Wavefront / BFS planner (implements C4)
│   │   └── astar.py                # B5 Mode 2 (Upgrade): 8-connected A* planner + octile heuristic (implements C4)
│   ├── ui/                         # PERSON B (Sim Part 2): Visualization & Interaction (pixels ONLY here!)
│   │   ├── renderer.py             # B3: Split-view Pygame renderer (m↔px, panes, poses, rays, path, HUD, reads C5)
│   │   └── controls.py             # B6: Live mouse-drag Goal G (on_goal_dragged) + demo hotkeys
│   ├── agent/                      # SHARED INTEGRATION (S1): Strict Belief Boundary
│   │   └── robot_agent.py          # Holds ONLY Odometry + OccupancyGrid + Planner + Controller (NO TrueWorld!)
│   └── engine/                     # SHARED INTEGRATION (S1): 1-Tick Sense-Plan-Act Loop
│       └── simulation.py           # Owns TrueWorld + Sensors + RobotAgent; emits C5 SimSnapshot
└── tests/                          # CROSS-OWNED SWAP-TESTS (A tests R3/R4; B tests R1/R2!)
    ├── test_kinematics.py          # Written/reviewed by Person B: equal/opposite/pivot + FK↔IK round-trip
    ├── test_odometry.py            # Written/reviewed by Person B: zero-noise match vs. noisy drift growth
    ├── test_occupancy_grid.py      # Written/reviewed by Person A: ray-marking free/occ/unknown + C-space
    └── test_planners.py            # Written/reviewed by Person A: Wavefront & A* paths + no-path None
```

### Day-1 Contracts (`C0–C6`) Unlocking 100% Parallel Work
| Contract | Exact Definition (`src/core/`) | Producer | Consumer(s) | Parallel Mock Strategy |
| :--- | :--- | :--- | :--- | :--- |
| **`C0` Core Types** | `Pose`, `Rectangle`, `Cell`, `WheelCommand`, `EncoderReading`, `BeamReading`, `ScanReading`, `BuildingMap`, `Configs` | Shared (`S0`) | All (`A1–A6`, `B1–B6`, `S1`) | Single source of truth for SI units (`m`, `s`, `rad`). |
| **`C1` Kinematics** | `step_pose(pose, cmd, dt) -> Pose`, `inverse_kin(v, w) -> WheelCommand` | Person A (`A1`) | Person A (`A4`, `A5`, `A6`) | Internal to Person A's track (DRY reuse). |
| **`C2` WorldQuery** | `get_solid_rects() -> list[Rectangle]`, `get_known_walls() -> list[Rectangle]` | Person A (`A2`/`A4`) | Person B (`B1` RangeSensor) | Person B tests `RangeSensor` on Day 1 using 3 dummy `Rectangle` boxes. |
| **`C3` MapMask** | `cspace_mask(r_m) -> ndarray[bool]`, `world_to_cell`, `cell_to_world` | Person B (`B2`/`B4`) | Person B (`B5`) & Person A (`A6` via agent) | Internal to Person B; cell-to-metre helper confirmed at `CONV 3`. |
| **`C4` Planner ABC** | `plan(cspace_mask, start_cell, goal_cell) -> list[Cell] \| None` | Shared ABC / Person B impls | Person A (`A6` Controller) & Shared (`S1`) | Person A tests `Controller` impls on Day 1 using a hardcoded 5-cell path. |
| **`C5` SimSnapshot** | Read-only render DTO (`seed`, poses, walls, obstacles, scan, 3-state grid, path, goal, status) + `on_goal_dragged(x, y)` | Shared (`S1`) | Person B (`B3` Renderer, `B6` Drag `G`) | Person B tests full Pygame Split-View + live drag `G` on Day 1 with a fake `SimSnapshot`. |
| **`C6` Controller ABC** | `compute(pose, path_xy_m) -> WheelCommand`, `goal_reached(pose, goal_xy_m) -> bool` | Shared ABC / Person A impls | Shared (`S1` `RobotAgent`) | Start with `SpinAndGoController` (Mode 1, default); swap in `LookaheadController` (Mode 2) later via `ControllerMode`. |

### How OOP Enforces the Capstone Information Barrier
- `TrueWorld` knows **all walls, hidden obstacles, and `true_pose`**.
- `RobotAgent.__init__` accepts **only** `(start_pose, goal_pos, known_walls_grid, kinematics, planner, controller)`; it literally has **no pointer** to `TrueWorld`.
- On every tick `dt`, `SimulationEngine.tick(dt)` executes the exact 4-step Sense–Update–Plan–Act contract:
  1. **Sense:** `enc = encoder_sensor.measure(last_cmd)` and `scan = range_sensor.scan(true_world, true_pose)`.
  2. **Estimate & Map:** `robot_agent.update_belief(enc, scan, dt)` updates `est_pose` (via `EncoderOdometry`) and marks rays on `OccupancyGrid` **anchored at `est_pose`** (NOT `true_pose`!).
  3. **Plan:** If path is missing, blocked on the updated grid, or robot deviated, `planner.plan(inflated_grid, est_cell, goal_cell)` runs.
  4. **Act:** `wheel_cmd = controller.compute_wheel_speeds(est_pose, path)` → `true_world.step_robot(wheel_cmd, dt)` applies Forward Kinematics to `true_pose` (stopping on physical collision).

---

## 6. Phase-by-Phase Build Plan & Slide-to-Project Questions

> **How to use this section:** Before writing code for any phase, **both teammates** read and answer every Slide-to-Project question below. Every question links directly to lecture material and prepares you for the TA's whiteboard defense.

---

### Phase 0: Shared Contracts, Coordinate Conventions & Environment (Day 1 Morning · Both)

#### Slide-to-Project Questions to Answer First
1. **(Lec 4 Slide 15 & Brief Rule 3) What is our global coordinate frame and unit convention?**
   - **Answer:** Right-handed 2D metric frame in **metres (`m`)**, **seconds (`s`)**, and **radians (`rad`)**. Origin $(0, 0)$ is the bottom-left (or top-left; pick **one** consistently! **Recommendation:** origin $(0,0)$ at top-left of building with $+x$ right, $+y$ down so it maps cleanly to row/col indices `col = floor(x / res)`, `row = floor(y / res)` and Pygame Y-down; or standard math Y-up and flip Y only in `renderer.py`; **we recommend standard math Y-up `(x right, y up, θ CCW from +x)`** so $\dot{x} = v\cos\theta$, $\dot{y} = v\sin\theta$, and $\omega > 0$ = counter-clockwise left turn match every slide in Lecture 4!).
2. **(Lec 4 Slides 17, 21, 22) Is $l$ the half-wheelbase or full wheelbase?**
   - **Answer:** Careful! Lecture 4 Slide 17 & Slide 21 define $l$ as the **half-distance** from robot center to each wheel (so full axle width $L = 2l$ and $\omega = \frac{r(\dot{\varphi}_R - \dot{\varphi}_L)}{2l}$), whereas Slide 22 casually calls $l$ "wheelbase". In code we name the attribute **`half_axle_length: float`** (e.g., `0.15 m`, full track width `0.30 m`) and **`wheel_radius: float = 0.05 m`** so there is **zero ambiguity** on the whiteboard or in code.
3. **(Brief Rule 2) What exact immutable data structures cross the `TrueWorld ↔ RobotAgent` boundary?**
   - **Answer:** Only 3 dataclasses cross:
     - `WheelCommand(left_rad_s: float, right_rad_s: float)` (Agent → World)
     - `EncoderReading(left_rad_s: float, right_rad_s: float)` (World → Agent)
     - `BeamReading(angle_rad: float, range_m: float, is_hit: bool)` (1 beam in the robot's local frame)
     - `ScanReading(beams: tuple[BeamReading, ...])` (1 full sweep, World → Agent)
4. **(Lec 5 Slide 17 & Lec 2 Slide 33) What building dimensions and grid cell resolution `r` give the best speed vs. precision trade-off?**
   - **Answer:** Building `12.0 m × 8.0 m` (realistic multi-room floorplan with hallways & doorways ≥ `1.2 m` wide), robot body radius `R = 0.20 m`, grid resolution `res = 0.20 m` → `60 × 40` cells (`2,400` cells total). Wavefront and A\* finish in **< 1 ms**, ray-casting is instant, and C-space inflation is cleanly `ceil(0.20 / 0.20) = 1` cell (plus optional `0.05 m` safety margin = `2` cells if doorways are ≥ `1.4 m`).

#### Step-by-Step Tasks (Phase 0)
- [ ] Initialize `uv` project with `pygame-ce`, `numpy`, `pytest` and verify `uv run pytest` passes.
- [ ] Co-write `src/core/types.py` (`Pose`, `Rectangle`, `WheelCommand`, `EncoderReading`, `BeamReading`, `ScanReading`, `Cell`) and `src/core/config.py` (`SimConfig`, `RobotConfig`, `NoiseConfig`, `GridConfig`).
- [ ] Agree on git branch workflow (`main` protected by teammate review; feature branches `feat/person-a-...`, `feat/person-b-...`).

---

### Phase 1: Differential Drive Kinematics (R1) & True World Physics (Day 1 Afternoon – Day 2 · Parallel)

#### Slide-to-Project Questions to Answer Before Coding
1. **(Lec 4 Slides 18–21 & Demo Q1) Write the exact Forward Kinematics equations. What happens when $\dot{\varphi}_L = \dot{\varphi}_R$, when $\dot{\varphi}_L = -\dot{\varphi}_R$, and when one wheel is 0?**
   - **Answer:**
     $$v = \frac{r}{2}(\dot{\varphi}_R + \dot{\varphi}_L), \qquad \omega = \frac{r}{2l}(\dot{\varphi}_R - \dot{\varphi}_L)$$
     $$\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta, \qquad \dot{\theta} = \omega$$
     - **Equal speeds ($\dot{\varphi}_L = \dot{\varphi}_R$):** $\omega = 0$, $v = r\dot{\varphi}$ → pure straight-line motion; ICR is at $\infty$.
     - **Opposite speeds ($\dot{\varphi}_L = -\dot{\varphi}_R$):** $v = 0$, $\omega = \frac{r\dot{\varphi}_R}{l}$ → pure rotation in place around robot center (ICR at midpoint).
     - **One wheel stationary ($\dot{\varphi}_L = 0$):** $v = \frac{r\dot{\varphi}_R}{2}$, $\omega = \frac{r\dot{\varphi}_R}{2l}$ → pivots in a circle of radius $R_{\text{ICR}} = l$ around the stopped wheel.
2. **(Lec 4 Slide 14 & Brief R1) How do we derive Inverse Kinematics from Forward Kinematics?**
   - **Answer:** Solve the $2 \times 2$ linear system for $(\dot{\varphi}_R, \dot{\varphi}_L)$ given desired $(v, \omega)$:
     $$\dot{\varphi}_R = \frac{v + l\omega}{r}, \qquad \dot{\varphi}_L = \frac{v - l\omega}{r}$$
     *Saturation detail:* If $\max(|\dot{\varphi}_L|, |\dot{\varphi}_R|) > \dot{\varphi}_{\max}$, scale **both** wheel speeds proportionally by $\frac{\dot{\varphi}_{\max}}{\max(|\dot{\varphi}_L|, |\dot{\varphi}_R|)}$ so the curvature $\omega/v$ (turn radius) is preserved instead of distorting the turn!
3. **(Lec 4 Slide 21) Euler vs. Midpoint (RK2) integration for pose update over `dt`?**
   - **Answer:** Using midpoint heading $\theta_{\text{mid}} = \theta + \frac{1}{2}\omega\,\Delta t$ gives $x' = x + v\cos(\theta_{\text{mid}})\,\Delta t$, $y' = y + v\sin(\theta_{\text{mid}})\,\Delta t$, $\theta' = \text{wrap}(\theta + \omega\,\Delta t)$, which is just 1 extra line over Euler, matches exact arc integration closely for small $\Delta t = 0.05\text{ s}$ (`20 Hz` physics).
4. **(Lec 3 Slide 21 & Lec 4 Slide 41) Why can't our robot slide sideways to dodge an obstacle?**
   - **Answer:** Standard fixed wheels impose a **non-holonomic sliding constraint** ($v_{\text{lateral}} = 0$ in the robot's local frame, Lec 4 Slide 28). So our controller must turn (`ω`) before or while driving forward (`v`).
5. **(Brief: Known Walls + Seeded Obstacles) How should `TrueWorld` guarantee a fair, reproducible seeded map?**
   - **Answer:** Use an isolated `np.random.Generator(np.random.PCG64(seed))` (never global `random` state!). Building walls are fixed geometric rectangles/segments (known to both `TrueWorld` and initial `OccupancyGrid`). Random obstacles (boxes/pillars of varying sizes, e.g. `0.4–1.0 m`) are placed strictly with clear keep-out zones around Start $S$ and Goal $G$. Note: Some seeds *may* legitimately seal off all paths to $G$, and that's actually GREAT for testing Demo Q4 (*"What does your planner do when no path exists?"*).

#### Step-by-Step Tasks (Phase 1)
- **Person A (`src/motion/kinematics.py`, `src/world/maps.py`, `src/world/true_world.py`):**
  - [ ] (`A1`) Implement `DifferentialDriveModel`: `wheel_to_twist(cmd) -> (v, omega)`, `inverse_kinematics(v, omega) -> WheelCommand` (with proportional scaling), `step_pose(pose, cmd, dt) -> Pose`, `wrap_angle(theta)`.
  - [ ] (`A2` + `A4`) Implement `BuildingMap` presets + seeded random obstacle generator + `TrueWorld` circle-vs-rect collision detection and `step_robot(cmd, dt)` calling `DifferentialDriveModel.step_pose` (implements `C2 WorldQuery`).
- **Person B (`src/ui/renderer.py` + `tests/test_kinematics.py`):**
  - [ ] (`B3`) Build `PygameRenderer` with `world_to_screen` / `screen_to_world` metric-to-pixel transforms, split-view layout, drawing walls, obstacles, Start `S`, Goal `G`, true/est poses, and seed banner against a mock `C5 SimSnapshot`.
  - [ ] (Swap-Test) Write `tests/test_kinematics.py` covering Lecture 4 Slide 22's 5 cases (straight, left curve, right curve, spin in place, pivot on 1 wheel) + FK↔IK round-trip.
- **Phase 1 Gate (End of Day 2):** Manual keyboard test (`WASD` → `(v, ω)` → IK → FK) drives the differential-drive robot smoothly in metres/seconds and stops cleanly on wall/obstacle collision.

---

### Phase 2: Noisy Wheel Encoders & Pose Estimation / Odometry (R2) (Day 2 Evening – Day 3)

#### Slide-to-Project Questions to Answer Before Coding
1. **(Lec 2 Slides 19, 37–38) How do we model both Systematic and Random errors in simulated wheel encoders?**
   - **Answer:** Given true commanded wheel speeds $(\dot{\varphi}_L, \dot{\varphi}_R)$:
     $$\tilde{\dot{\varphi}}_L = (1 + b_L)\,\dot{\varphi}_L + \varepsilon_L, \qquad \varepsilon_L \sim \mathcal{N}\!\left(0,\; (\sigma_{\text{rel}}|\dot{\varphi}_L| + \sigma_0)^2\right)$$
     $$\tilde{\dot{\varphi}}_R = (1 + b_R)\,\dot{\varphi}_R + \varepsilon_R, \qquad \varepsilon_R \sim \mathcal{N}\!\left(0,\; (\sigma_{\text{rel}}|\dot{\varphi}_R| + \sigma_0)^2\right)$$
     - $b_L, b_R$ (e.g., $+0.015$, $-0.010$): **systematic error** (slightly mismatched tire radius / wheel slip bias, Lec 2 Slide 38).
     - $\varepsilon_L, \varepsilon_R$: **random Gaussian error** scaled by wheel speed (faster motion = more slip/variance, Lec 8 velocity noise principle) + small baseline floor $\sigma_0$ (only when moving, so a stationary robot doesn't jitter).
     - **Important:** When the robot physically hits an obstacle in `TrueWorld` (slipping/blocked wheels), `true_pose` stops moving, while wheels may still report motion (or report slip), creating a super realistic belief-vs-reality divergence!
2. **(Demo Q2) Why does the estimated pose drift away from the true pose, and what makes it drift faster?**
   - **Answer:** Odometry is **open-loop dead reckoning** (integrating noisy wheel increments over time without any external reference). Every tick's error adds to the previous estimate (random walk variance grows linearly with distance/time, $\propto t$). Specifically, **heading error $\Delta\theta$ is the worst culprit**: a small $5^\circ$ heading error causes lateral position error to grow *linearly with every metre driven forward* ($\Delta y \approx d \sin\Delta\theta$). What makes it drift **faster**?
     - Higher encoder variance $\sigma_{\text{rel}}$ or larger systematic wheel bias $b_L \neq b_R$ (causes constant curve bias!).
     - Tight/frequent turning (angular errors accumulate directly into $\theta$).
     - Wheel slip during collisions or high speeds.
     - Narrower wheelbase $2l$ (since $\omega = \frac{r(\dot{\varphi}_R - \dot{\varphi}_L)}{2l}$, dividing encoder noise by a smaller $2l$ amplifies angular noise!).
3. **(Brief R2) How do we prove the robot drives on its *estimate*, not its true pose?**
   - **Answer:** `PygameRenderer` draws **True Pose** (solid sapphire circle + heading arrow + solid trail) AND **Estimated Pose** (vibrant coral dashed outline + heading arrow + dashed trail) simultaneously, plus live HUD readout of Euclidean pose error $\|\mathbf{p}_{\text{true}} - \mathbf{p}_{\text{est}}\|$ (in `m`) and heading error $|\theta_{\text{true}} - \theta_{\text{est}}|$ (in `deg`). And in code, `RobotAgent` literally never sees `true_pose`.

#### Step-by-Step Tasks (Phase 2)
- **Person A (`src/motion/encoder_sensor.py`, `src/motion/odometry.py`):**
  - [ ] (`A3`) Implement `EncoderSensor` with seeded RNG and 3 live presets: `LOW` (subtle realistic noise), `MEDIUM` (default demo noise), `HIGH` (strong noise/bias to trigger deliberate failure!).
  - [ ] (`A5`) Implement `EncoderOdometry` reusing `DifferentialDriveModel.step_pose(est_pose, enc_reading, dt)` (100% DRY).
- **Person B (`src/ui/renderer.py` + `tests/test_odometry.py`):**
  - [ ] (`B3`) Render both poses + trajectory trails + live error telemetry panel (`True (x,y,θ)`, `Est (x,y,θ)`, `Drift (m, deg)`).
  - [ ] (Swap-Test) Write `tests/test_odometry.py`: verify zero-noise matches `true_pose` to `< 1e-9 m`, and non-zero noise produces measurable drift over a 5 m drive.
- **Phase 2 Gate (End of Day 3 Morning):** Drive a square manually; watch the coral estimated trail slowly peel away from the sapphire true trail, with drift accelerating on turns and under the `HIGH` noise preset.

---

### Phase 3: Range Sensor & Probabilistic Occupancy Grid Mapping (R3) (Day 3 – Day 4)

#### Slide-to-Project Questions to Answer Before Coding
1. **(Lec 2 Slide 26 & Brief R3) How many rays, field of view, and max range should our 2D range sensor have?**
   - **Answer:** e.g., **15–21 rays** across a **180° front arc** (or **24 rays across 360°**; **Recommendation: 15–19 rays across 180°–240° front-facing arc, max range `3.5 m`**). Why? Front-facing fan looks unmistakably like a real mobile robot sensor, leaves areas behind the robot visibly `UNKNOWN` (great for Demo Q3!), and 15–19 rays are fast, readable on screen, and still catch narrow obstacles.
2. **(Lec 2 Slide 38) How do we cast rays against `TrueWorld` and add range noise?**
   - **Answer:** Analytic ray-vs-segment / ray-vs-AABB intersection (exact continuous distance $d_{\text{true}} \in [0, R_{\max}]$) against all true walls and hidden obstacles. If a ray hits at $d_{\text{true}} < R_{\max}$, return $\tilde{d} = \text{clip}(d_{\text{true}} + \mathcal{N}(0, \sigma_r^2),\; 0.05,\; R_{\max})$ with `is_hit = True`; otherwise return `R_max` with `is_hit = False`.
3. **(Lec 5 Slide 17 & Demo Q3) How does occupancy grid updating work, and which cells become Free, Occupied, or stay Unknown?**
   - **v1 Simple Baseline (Start here, matches `capstone-revised.pdf`):** Store one `0/1/2` array (`0 = UNKNOWN`, `1 = FREE`, `2 = OCCUPIED`, known walls locked `2`). Walk half-cell footsteps (`0.10 m`) along each beam from `est_pose` to mark pass-through cells `FREE` and hit endpoint `OCCUPIED` (max-range miss marks tip `FREE`).
   - **Optional Upgrade (Log-odds + Bresenham, only if time allows):** Each grid cell $(i, j)$ stores log-odds $L_{i,j} = \log\frac{p_{i,j}}{1 - p_{i,j}}$, initialized to $L_0 = 0$ ($p = 0.50 \Rightarrow$ **`UNKNOWN`**), while known building walls are locked to `L_wall = +5.0` ($p \approx 0.993 \Rightarrow$ **`OCCUPIED`**).
   - For each ray cast from the robot's **estimated pose** $(\hat{x}, \hat{y}, \hat{\theta})$ at beam angle $\hat{\theta} + \alpha_k$ out to measured distance $\tilde{d}_k$:
     - Trace grid cells from the robot cell to the endpoint cell using **Bresenham's line algorithm** (written manually from scratch!).
     - Every cell **strictly before** the endpoint was passed through by the beam → **decrease** log-odds: $L_{i,j} \leftarrow \text{clip}(L_{i,j} + l_{\text{free}},\; L_{\min},\; L_{\max})$ (e.g., $l_{\text{free}} = -0.4$).
     - If `is_hit == True`, the **endpoint cell** blocked the beam → **increase** log-odds: $L_{i,j} \leftarrow \text{clip}(L_{i,j} + l_{\text{occ}},\; L_{\min},\; L_{\max})$ (e.g., $l_{\text{occ}} = +0.85$).
     - If `is_hit == False` (max range reached with no hit), all cells along the ray get $l_{\text{free}}$ and **no** occupied cell is marked at the end!
   - Probability is $OC_{i,j} = \frac{1}{1 + e^{-L_{i,j}}}$. Three discrete states for display & planning:
     - `FREE`: $OC_{i,j} < 0.35$
     - `OCCUPIED`: $OC_{i,j} > 0.65$
     - `UNKNOWN`: $0.35 \le OC_{i,j} \le 0.65$
   - **Demo Q3 answer:** *"A cell is marked FREE because one or more sensor rays traveled through it without hitting an obstacle, pulling its log-odds below the free threshold. Cells behind obstacles, outside sensor range `3.5 m`, or outside the sensor's field of view stay UNKNOWN because no ray has ever reached them."*
4. **(Lec 6 Slide 16) How do we build the C-space inflated planning grid without corrupting the visual occupancy grid?**
   - **Answer:** Keep the raw `OccupancyGrid` (log-odds / 3-state) untouched for display and updates. Expose a derived `get_planning_mask(robot_radius_m)` method that marks a cell blocked if it is `OCCUPIED` OR within Euclidean distance $\le R_{\text{inflate}}$ (`robot_radius + safety_margin`, e.g., `1–2` cells) of any `OCCUPIED` cell. Never mutate the raw belief grid!
5. **(Crucial subtlety!) What happens to the occupancy map when odometry drifts?**
   - **Answer:** Because the robot places ray endpoints relative to its **estimated pose** $\hat{p}$, pose drift causes obstacles to be painted slightly shifted (or "double-walled") on the robot's map! This is **not a bug**: it is a classic real-world robotics phenomenon directly illustrating why R2 drift matters and gives you an extraordinary explanation for the TA demo!

#### Step-by-Step Tasks (Phase 3)
- **Person B (`src/perception/range_sensor.py`, `src/perception/occupancy_grid.py`, `src/ui/renderer.py`):**
  - [ ] (`B1`) Implement analytic ray-vs-AABB/segment `RangeSensor.scan(world_query, true_pose)` with Gaussian range noise (reads `C2 WorldQuery`, confirmed at `CONV 2`).
  - [ ] (`B2` + `B4`) Implement `OccupancyGrid`: metric↔grid coordinate conversion (`world_to_cell`, `cell_to_world_center`), manual Bresenham ray tracer, log-odds update (protecting known walls), 3-state classification (`UNKNOWN / FREE / OCCUPIED`), and non-destructive C-space inflation mask (`C3`).
  - [ ] (`B3`) Complete the **side-by-side split view**: Left = **True World** (walls, hidden obstacles, true pose, actual rays), Right = **Robot's Belief Map** (3-state occupancy grid: slate-grey Unknown, porcelain Free, sapphire Occupied, soft-rose C-space halo, estimated pose, planned path).
- **Person A (Cross-review + Swap-Test `tests/test_occupancy_grid.py`):**
  - [ ] Write unit tests verifying: walls initialized occupied, unseen areas stay unknown, ray passing through empty space marks free cells and endpoint occupied, max-range no-hit ray does NOT mark occupied at tip, C-space expands occupied cells by `ceil(R / res)`.
- **Phase 3 Gate (End of Day 4 Morning):** Drive manually in split-view; watch the right-hand Robot Map carve out free corridors and reveal hidden obstacles live as rays sweep across them!

---

### Phase 4: Path Planning (Wavefront + A\*), Replanning & Autonomous Control (R4 + R1) (Day 4 – Day 6)

#### Slide-to-Project Questions to Answer Before Coding
1. **(Lec 6 Slides 21–22) How does Wavefront (Mode 1: Primary) work on our occupancy grid?**
   - **Answer:** BFS expanding **backward from the Goal cell $G$**:
     1. Mark all C-space-blocked (`OCCUPIED` + inflated) cells as `-1` (impassable). Treat **`UNKNOWN` and `FREE` as traversable** (optimistic planning: the robot assumes unexplored rooms might be open until its sensor proves otherwise!).
     2. Initialize `dist[goal] = 0`, push `goal` into a `collections.deque` FIFO queue.
     3. Pop cell `c`; for each valid 4-neighbor (or 8-neighbor) `n` that is traversable and unlabeled, set `dist[n] = dist[c] + 1` and push `n`. Stop early when `start` is reached (or continue slightly for full heatmap visualization!).
     4. **Path Extraction:** Start at `start` cell; repeatedly step to the neighbor with strictly smallest `dist` until reaching `goal` (`dist == 0`).
   - **Why Wavefront first?** ~35 lines of pure Python (`deque`), provably **sound and complete** (Lec 6 Slide 15), guaranteed shortest path in grid hops, zero heuristic bugs, and we can optionally visualize the wavefront distance gradient on the map!
2. **(Lec 6 Slide 20) How does 8-connected A\* (Mode 2: Toggleable Upgrade) improve on Wavefront?**
   - **Answer:** Uses `heapq` priority queue ordered by $f(n) = g(n) + h(n)$:
     - **8-connected moves:** orthogonal cost $1.0$, diagonal cost $\sqrt{2}$, with **no corner cutting** (a diagonal move `(dx, dy)` is allowed ONLY if both adjacent cardinal cells `(x+dx, y)` and `(x, y+dy)` are also free!).
     - **Admissible & consistent heuristic:** Octile distance $h(n) = \max(|\Delta x|, |\Delta y|) + (\sqrt{2}-1)\min(|\Delta x|, |\Delta y|)$ (or Euclidean distance).
     - **Why smoother?** Produces diagonal straight segments instead of stair-stepping, expands far fewer nodes than BFS/Wavefront, and stays 100% optimal.
3. **(Demo Q4) What happens when NO path exists (blocked corridor, or robot starts inside inflated margin)?**
   - **Answer:**
     - **Edge case 1 (Robot slightly inside inflated C-space due to drift):** Allow the planner to escape from the robot's current cell into adjacent free cells (or temporarily relax inflation by 1 cell only at the start cell) so slight drift doesn't falsely freeze the robot.
     - **Edge case 2 (Genuinely no collision-free path on the belief grid):** Queue/open-set empties without reaching `start`/`goal` → planner returns `None`. The robot **stops safely (`WheelCommand(0, 0)`)**, transitions state to `NO_PATH_FOUND`, and displays a clear red banner on the HUD explaining why no path exists on its current map!
4. **(Brief R4) When should the robot replan?**
   - **Answer:** On every tick after `OccupancyGrid.update(scan)`:
     - Check whether **any remaining cell** along the current planned path is now blocked in the C-space planning grid (newly discovered obstacle!).
     - Also replan if the robot has no path yet, or if its estimated pose drifted more than `0.6 m` off the current path.
     - **Efficiency:** Only replan when triggered (plus optional periodic throttle, e.g., max every `0.25 s`) so the simulation stays smooth at 60 FPS!
5. **(Lec 4 + Lec 6) How does the `Controller` (`C6`) turn discrete grid cells into `(v, ω)` → wheel speeds `(φ̇_L, φ̇_R)`?**
   - **Answer:** Just like `C4 Planner`, we put path-following behind a small `C6 Controller` ABC (`ControllerMode`: `SPIN_AND_GO` vs. `LOOKAHEAD`). Neither algorithm comes directly from Lectures 1–8; both are simple practical glue bridging the Lecture 6 grid path to Lecture 4 Inverse Kinematics (DWA from Lec 6 Slide 45 is intentionally skipped for our 1-week scope because arc simulation and weight tuning add unnecessary complexity).
     1. Convert path cells to world-metre waypoints (`cell_to_world_center`).
     2. **Mode 1 (`SpinAndGoController`, Default / Simplest first):** Aim directly at the **next cell center** along the path (advance when close). Easiest to write (~10 lines), hugs cell centers, and never cuts corners.
     3. **Mode 2 (`LookaheadController`, Optional Upgrade):** Pick the first waypoint along the remaining path at distance $\ge L_{\text{lookahead}}$ (e.g., `0.40 m`) from `est_pose` (or the final goal if closer) for smoother curved turns around 90° corners.
     4. Compute desired heading $\theta_{\text{des}} = \text{atan2}(y_w - \hat{y}, x_w - \hat{x})$ and wrapped heading error $e_\theta = \text{wrap}(\theta_{\text{des}} - \hat{\theta}) \in [-\pi, \pi]$.
     5. **Turn-then-drive / smooth proportional law:**
        - If $|e_\theta| > 45^\circ$: rotate in place ($v = 0$, $\omega = \text{clip}(k_\omega e_\theta, -\omega_{\max}, \omega_{\max})$), which prevents wide arcs that clip doorways!
        - Else: $v = v_{\max} \cdot \cos(e_\theta) \cdot \min(1, \frac{d_{\text{goal}}}{0.5})$ and $\omega = \text{clip}(k_\omega e_\theta, -\omega_{\max}, \omega_{\max})$.
     6. Pass $(v, \omega)$ into `DifferentialDriveModel.inverse_kinematics(v, ω)` → `WheelCommand(wl, wr)`.
     7. Goal reached when $\|\mathbf{p}_{\text{est}} - \mathbf{p}_{\text{goal}}\| < 0.25\text{ m}$ → command `WheelCommand(0, 0)`, status = `GOAL_REACHED`!

#### Step-by-Step Tasks (Phase 4)
- **Person B (`src/planning/wavefront.py`, `src/planning/astar.py`, `src/ui/controls.py`):**
  - [ ] (`B5`) Implement `WavefrontPlanner` (Mode 1: Primary) behind `C4 Planner` ABC first; verify end-to-end!
  - [ ] (`B5`) Implement `AStarPlanner` (Mode 2: Upgrade, 8-connected with no-corner-cutting + octile heuristic).
  - [ ] (`B6`) Add interactive demo controls in `src/ui/controls.py` (confirmed at `CONV 4`):
    - `Space`: Pause / Resume
    - `S`: Single-step **1 tick** (invaluable for walking the TA through `Sense → Update → Plan → Act`!)
    - **Mouse Drag on `G`**: Drag the Goal `G` live mid-simulation (`screen_to_world` → `engine.set_goal(x, y)`) to wake the robot and trigger instant replanning on its current occupancy grid!
    - `M`: Cycle pre-loaded `BuildingMap` presets (data-driven schema ready for a future visual Map Builder!)
    - `R`: Reset same seed · `N`: Random new seed · `1/2/3`: Noise presets (`LOW / MED / HIGH`)
    - `P`: Toggle Planner (`Wavefront` ↔ `A*`) · `I`: Toggle C-space inflation overlay · `F`: Load curated **Failure Demo Seed**
- **Person A (`src/motion/controller.py` + Swap-Test `tests/test_planners.py`):**
  - [ ] (`A6`) Implement `SpinAndGoController` (Mode 1 default) first behind `C6 Controller` ABC, then `LookaheadController` (Mode 2 optional upgrade), both reusing `A1` IK and goal arrival check (confirmed against `C3`/`C4` at `CONV 3`).
  - [ ] (Swap-Test) Test Wavefront & A\* on open grids, U-shaped traps, narrow doorways, and sealed-off no-path grids.
- **Both (`S1`: `src/agent/robot_agent.py`, `src/engine/simulation.py`, `main.py`):**
  - [ ] Wire `RobotAgent` (replan trigger + belief updates) and `SimulationEngine.tick(dt)` strictly honoring the 4-stage Sense → Estimate/Map → Plan → Act tick and emitting `C5 SimSnapshot`.
- **Phase 4 Gate (End of Day 6):** Robot autonomously navigates from $S$ to $G$ across 10+ random seeds, visibly replanning around newly discovered obstacles, stopping cleanly when no path exists, and cleanly demonstrating a drift-induced failure on the `HIGH` noise preset!

---

### Phase 5: Demo Polish, Failure Analysis & Optional Stretch (Day 6 Evening – Day 7)

1. **Mandatory Demo Polish (Priority 1, `CONV 5`):**
   - Run 20 seeds (`seed=1..20`) and log success rate, replan counts, and drift metrics.
   - Select **1 reproducible Failure Seed + Noise Preset** (e.g., high systematic wheel bias causes the estimated pose to drift sideways by `0.5 m`; the robot believes it is centered in a doorway, drives forward, physically bumps the true doorframe, and paints a shifted ghost wall on its belief map; then explain every line of why its action followed logically from its belief!).
   - Do a timed **10-minute TA Demo Dry-Run** where Person A explains Person B's sensors/occupancy grid/planners on a whiteboard and Person B explains Person A's kinematics/odometry/controller on a whiteboard.
2. **Optional "Above and Beyond" (ONLY if Phases 0–4 are 100% done early):**
   - Add `src/localization/particle_filter.py` (Monte Carlo Localization from Lecture 8) using 4–6 known wall beacons, behind a toggleable `L` key (`MCL: OFF / ON`), so you can show the TA the exact same failure seed failing with odometry alone (`OFF`) and succeeding with particle-filter correction (`ON`).

---

## 7. Balanced 50/50 Ownership, Parallel Tasks & Conversation Checkpoints

### 15-Task Parallel Breakdown (Zero Cross-Person Blocking After `CONV 1`)
| Wave | Task ID | Granular Task | Owner | Lecture / Req | Depends On |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Day 1 AM** | **S0** | `uv` setup + Shared Contracts `C0–C5` | **Shared** | Foundation (`CONV 1`) | *(none)* |
| **Wave 1** | **A1** | Differential Drive FK & IK (`motion/kinematics.py`, DRY `C1`) | **Person A** | **R1** · Lec 3–4 | `C0` |
| *(parallel)* | **A2** | Sim Part 1a: `BuildingMap` presets + seeded obstacles (`world/maps.py`) | **Person A** | **Sim World** | `C0` |
| | **A3** | Noisy Wheel Encoders (`motion/encoder_sensor.py`) | **Person A** | **R2** · Lec 2 | `C0` |
| | **B1** | 2D Range Sensor / Lidar (`perception/range_sensor.py`) | **Person B** | **R3** · Lec 2 | `C0`, `C2` *(mock)* |
| | **B2** | Occupancy Grid & Log-Odds (`perception/occupancy_grid.py`) | **Person B** | **R3** · Lec 5 | `C0` |
| | **B3** | Sim Part 2a: Pygame Split-View Renderer (`ui/renderer.py`) | **Person B** | **Sim UI** | `C0`, `C5` *(mock)* |
| **Wave 2** | **A4** | Sim Part 1b: `TrueWorld` physics + collision (`world/true_world.py`, `C2`) | **Person A** | **R1 + Sim World** | `A1`, `A2` |
| *(parallel)* | **A5** | Odometry Estimator (`motion/odometry.py`, reuses `A1`) | **Person A** | **R2** · Lec 4 | `A1`, `A3` |
| | **A6** | Path Controller (`motion/controller.py`, `C6`: SpinAndGo + Lookahead, uses `A1` + `C4`) | **Person A** | **R1+R4** · Lec 4, 6 | `A1`, `C4` *(mock)* |
| | **B4** | C-Space Obstacle Inflation (`perception/occupancy_grid.py`, `C3`) | **Person B** | **R3+R4** · Lec 6 | `B2` |
| | **B5** | Wavefront (Mode 1) + A\* (Mode 2) (`planning/wavefront.py`, `astar.py`) | **Person B** | **R4** · Lec 6 | `B4`, `C4` |
| | **B6** | Sim Part 2b: Live Drag Goal `G` + Hotkeys (`ui/controls.py`) | **Person B** | **Sim UI** | `B3`, `C5` *(mock)* |
| **Wave 3** | **S1** | Sim Part 3: `RobotAgent` + `SimulationEngine` + `main.py` | **Shared** | **Lec 1 Loop** | `A4–A6` + `B1, B4–B6` |
| **Wave 4** | **S2** | Swap-Tests, Failure Seed & Reversed Whiteboard Prep | **Shared** | **Demo `a–c`** | `S1` |

### Where Person A & Person B Must Talk (`CONV 1`–`CONV 5`)
| Checkpoint | When | Exact Things to Confirm Together | What It Unlocks |
| :--- | :--- | :--- | :--- |
| **`CONV 1` Lock Contracts** | Day 1 AM (60 min) | Math Y-up `Pose`, exact `C0–C6` fields, `BuildingMap` schema, `[OPEN]` numeric defaults (`R, r, l, res_m, FOV, noise`), zero-conflict folder rules. | 100% parallel Wave 1 (`A1–A3` and `B1–B3`). |
| **`CONV 2` World ↔ Sensor (`C2`)** | Day 2 Midday (15 min) | `Rectangle(x_m, y_m, width_m, height_m)` with `(x_m, y_m)` = bottom-left corner, known walls vs. hidden obstacles, 1-room ray hit sanity check. | Real `TrueWorld` replaces B's dummy rectangles in `RangeSensor` & `OccupancyGrid`. |
| **`CONV 3` Grid/Plan ↔ Ctrl (`C3`/`C4`/`C6`)** | Day 2 Evening (15 min) | `Cell(row, col)` axis order, `cell_to_world_center()` math, `start -> goal` path order, `None` (`NO_PATH`) & inflated start-cell escape rule. | Real Wavefront/A\* replaces A's dummy path in `Controller` (`SpinAndGo` / `Lookahead`). |
| **`CONV 4` Snapshot & Drag `G` (`C5`)** | Day 3 Evening (20 min) | Exact `SimSnapshot` fields (3-state enum, C-space overlay, trails, drift HUD), dropping `G` in known wall vs. hidden obstacle, hotkeys. | Shared `S1` end-to-end integration. |
| **`CONV 5` Swap-Test & Rehearsal** | Day 6–7 (30 min) | Swap-test PRs pass (`A` tests R3/R4; `B` tests R1/R2), lock curated Failure Seed (`F`), reversed whiteboard rehearsal. | 10-minute TA live demo readiness. |

### 3 Rules to Guarantee Both Teammates Understand 100% of the Code
1. **Swap-Test Rule:** Person A writes/extends unit tests for **R3 (`OccupancyGrid`)** & **R4 (`Wavefront/A*`)**; Person B writes/extends unit tests for **R1 (`Kinematics`)** & **R2 (`Odometry`)**. You cannot test what you don't understand.
2. **No Black-Box Commits:** Every class has concise docstrings stating the **lecture slide & equation** it implements (e.g., `# Lec 4 Slide 21: v = r/2 * (w_r + w_l)`), and every PR gets a 10-minute walkthrough before merging to `main`.
3. **Reversed Whiteboard Rehearsal (Day 7, `CONV 5`):** Person A explains Log-Odds Occupancy Grid + Ray-Casting + Wavefront/A\* on the board; Person B explains Forward/Inverse Kinematics + Encoder Drift + Lookahead Control on the board.

---

## 8. TA 10-Minute Live Demo Cheat Sheet (from `capstone-revised.pdf` p. 2)

| TA Question | Ready Answer (Ground Truth in Our Code) |
|---|---|
| **1. Walk through one tick (`Sense → Map → Plan → Act`)** | Pause (`Space`), hit `S` (1-tick step), and point directly to `SimulationEngine.tick(dt)` + Diagram 1: `RangeSensor`/`EncoderSensor` → `RobotAgent.update_belief()` → `Planner.plan()` (on trigger) → `Controller` (`SpinAndGo` / `Lookahead`) → `IK` → `TrueWorld.step_robot()`. |
| **2. Write FK on the board. Equal vs. opposite wheel speeds?** | $v = \frac{r}{2}(\dot{\varphi}_R+\dot{\varphi}_L)$, $\omega = \frac{r}{2l}(\dot{\varphi}_R-\dot{\varphi}_L)$, $\dot{x}=v\cos\theta$, $\dot{y}=v\sin\theta$, $\dot{\theta}=\omega$. Equal $\Rightarrow \omega=0$ straight line (ICR at $\infty$). Opposite $\Rightarrow v=0$ spin in place (ICR at center). |
| **3. Why does estimated pose drift, and what makes it drift faster?** | Open-loop integration accumulates every tick's random Gaussian + systematic encoder error; small heading errors rotate all subsequent forward travel. Faster drift from: higher $\sigma_{\text{rel}}$, stronger bias $b_L \neq b_R$, frequent turns, collision wheel slip, or narrower axle $2l$. |
| **4. Point to a FREE cell & UNKNOWN cells: why?** | FREE: sensor rays passed through that cell without hitting, lowering log-odds below `0.35`. UNKNOWN: cells behind obstacles (occluded), beyond max range `3.5 m`, or outside the sensor's FOV, so never intersected by a ray (`OC ≈ 0.50`). |
| **5. Why does your planner find this path? What if no path exists?** | Wavefront (BFS from $G$) guarantees minimum grid steps on the C-space inflated belief grid (treating Unknown optimistically as traversable). A\* (`P` toggle) finds minimum Euclidean/octile path with 8-connected no-corner-cutting moves. If no path exists, planner returns `None` → robot commands `(0, 0)` and enters `NO_PATH_FOUND`. |
| **6. Show one failure: belief vs. reality!** | Hit `F` (curated failure seed + `HIGH` bias): estimated pose drifts laterally; the robot *believes* it is aligned with the doorway and commands straight wheel speeds `(φ̇_L = φ̇_R)`, colliding with the real doorframe and painting a shifted obstacle on its map. Every action was optimal *for its mistaken belief*. |
