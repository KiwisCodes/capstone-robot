# Blank-Canvas Question Tree: Autonomous Delivery Robot Capstone

> Start from **nothing** (blank canvas) and trace every question needed to understand, design, build, test, and defend this project.
>
> **Legend:**
> - `[FIXED]`: Required by the capstone brief, physical laws, or lecture theory (must understand & obey).
> - `[DECIDED]`: Already agreed in our design interview (can still be revised).
> - `[OPEN]`: Still open for your team to decide before/during implementation.

```text
What do we need to do to build an autonomous delivery robot simulation from scratch?
│
├── 1. THE WORLD & SIMULATION (Where does the robot live, and how does time work?)
│   ├── What kind of space is the building?
│   │   ├── 2D plane vs. 3D world? ................................................. [FIXED: 2D grid/plane world]
│   │   ├── What physical size is the building (width × height in metres)? ......... [OPEN: e.g., 12m × 8m]
│   │   ├── What layout do the known walls have (rooms, corridors, doors)? ......... [OPEN: floorplan design]
│   │   └── Where are Start (S) and Goal (G) placed? ............................... [OPEN: fixed corners vs. seeded]
│   │
│   ├── What units and coordinate frame do we use?
│   │   ├── Physical units? ........................................................ [FIXED: metres, seconds, radians]
│   │   ├── Where is the origin (0,0) and which way is +Y (math Y-up vs screen)? ... [OPEN: recommend math Y-up]
│   │   └── Where does metre-to-pixel conversion happen? ........................... [FIXED: renderer only]
│   │
│   ├── How do random obstacles exist in the world?
│   │   ├── How are they generated and reproduced? ................................. [FIXED: from a visible seed]
│   │   ├── What shapes & sizes are obstacles (rectangles, boxes, grid cells)? ..... [OPEN: e.g., 0.4–1.0m rects]
│   │   ├── How many obstacles / what density? ..................................... [OPEN: e.g., 10–18 obstacles]
│   │   ├── How do we prevent obstacles from spawning on top of S or G? ............ [OPEN: keep-out radius around S & G]
│   │   └── Should a seed be allowed to completely block all paths to G? ........... [OPEN: allow (great for Demo Q4!) or retry]
│   │
│   ├── What happens physically when the robot hits a wall or obstacle?
│   │   ├── How do we detect collision (point vs. circular robot body radius R)? ... [OPEN: recommend circle-vs-rect]
│   │   ├── What happens to the robot's motion on collision (stop vs. slide)? ...... [OPEN: stop at contact / zero pose delta]
│   │   └── Do the wheel encoders still report spinning (slip) during collision? ... [OPEN: realistic slip vs. zero encoder]
│   │
│   ├── How does time advance?
│   │   ├── Fixed simulation timestep dt (e.g. 0.05s = 20 Hz) vs. variable FPS? .... [OPEN: recommend fixed dt = 0.05s]
│   │   └── Can we pause and step exactly 1 tick at a time (for debugging/demo)? ... [OPEN: Space pause + S single-step]
│   │
│   └── How do we prevent the robot from cheating?
│       └── Strict separation between TrueWorld and Robot's own Belief/Map? ........ [FIXED: Robot never reads TrueWorld]
│
├── 2. THE ROBOT BODY & MOTION (R1) (What is the robot, and how does it move?)
│   ├── What physical drive mechanism does the robot have?
│   │   ├── Wheel configuration? ................................................... [DECIDED: 2 active drive wheels + 1 passive caster (simplest stable)]
│   │   ├── Why add a passive caster instead of self-balancing? .................... [FIXED: 3 points = static stability (Lec 3 Slide 28); 0 kinematic constraint (Lec 4 Slide 33), 0 physics code]
│   │   ├── Why can't the robot slide sideways? .................................... [FIXED: non-holonomic constraint, Lec 3–4]
│   │   └── What are the robot's physical dimensions?
│   │       ├── Robot body radius R (m)? ........................................... [OPEN: e.g., 0.20 m]
│   │       ├── Wheel radius r (m)? ................................................ [OPEN: e.g., 0.05 m (Lec 4 Slide 22)]
│   │       ├── Distance between wheels (full 2l vs. half-axle l in m)? ............ [OPEN: e.g., l = 0.15 m, full = 0.30 m]
│   │       └── Max wheel speed φ̇_max (rad/s) & max linear speed v_max (m/s)? ...... [OPEN: e.g., v_max = 0.8 m/s]
│   │
│   ├── How do we describe the robot's state (pose)?
│   │   └── State vector p = (x, y, θ) in global frame? ............................ [FIXED: Lec 4 Slide 15]
│   │
│   ├── Forward Kinematics (R1a): How do wheel speeds move the robot?
│   │   ├── Formula from (φ̇_L, φ̇_R) to linear speed v and turn rate ω? ............ [FIXED: v = r/2(φ̇_R+φ̇_L), ω = r/2l(φ̇_R-φ̇_L)]
│   │   ├── Formula from (v, ω, θ) to global velocities (ẋ, ẏ, θ̇)? ................ [FIXED: ẋ=v cosθ, ẏ=v sinθ, θ̇=ω]
│   │   ├── Special cases: equal speeds, opposite speeds, one wheel stopped? ....... [FIXED: straight / spin / pivot, Demo Q]
│   │   └── Numerical integration over dt (Euler vs. midpoint/exact arc)? .......... [OPEN: recommend midpoint RK2]
│   │
│   └── Inverse Kinematics (R1b): How do we turn desired (v, ω) into wheel speeds?
│       ├── Formula from (v, ω) to (φ̇_L, φ̇_R)? ..................................... [FIXED: φ̇_R=(v+lω)/r, φ̇_L=(v-lω)/r]
│       └── What if computed wheel speed exceeds motor limit φ̇_max? ................ [OPEN: proportional scale vs. hard clip]
│
├── 3. SENSORS & REALISTIC NOISE (R2 & R3) (How does the robot perceive itself & the world?)
│   ├── What two categories of sensors does the robot need? (Lec 2 Slide 15)
│   │   ├── Proprioceptive (internal motion): Simulated Wheel Encoders ............. [FIXED: required by R2]
│   │   └── Exteroceptive (external environment): 2D Multi-Ray Range Sensor ........ [FIXED: required by R3]
│   │
│   ├── Wheel Encoders (R2): How do we simulate imperfect wheel measurements?
│   │   ├── What types of sensor error exist? ...................................... [FIXED: Systematic + Random, Lec 2 Slide 38]
│   │   ├── What noise model do we choose? ......................................... [DECIDED: speed-scaled Gauss + small bias]
│   │   ├── What exact noise values (σ_rel, bias b_L/b_R) for Low/Med/High? ........ [OPEN: tune so drift is clear & controllable]
│   │   └── Should noise stop when wheel speed is 0 (no jitter while parked)? ...... [OPEN: recommend yes]
│   │
│   └── Range Sensor / 2D Lidar (R3): How does the robot see obstacles?
│       ├── How many rays should it cast? .......................................... [OPEN: e.g., 15–19 rays]
│       ├── What field of view (front 180°/240° vs. full 360°)? .................... [OPEN: front arc makes UNKNOWN areas obvious]
│       ├── What maximum sensing range R_max (in metres)? .......................... [OPEN: e.g., 3.5 m]
│       ├── How do we compute each ray's true hit distance in TrueWorld? ........... [OPEN: analytic ray-rect vs. DDA step]
│       ├── How much Gaussian range noise σ_r (m) do we add to hits? ............... [DECIDED: Gaussian; exact σ_r OPEN, e.g. 0.03m]
│       └── How do we distinguish "hit an obstacle" vs. "reached max range"? ....... [FIXED: BeamReading(angle_rad, range_m, is_hit)]
│
├── 4. POSE ESTIMATION / ODOMETRY (R2) (Where does the robot think it is?)
│   ├── How does the robot update its estimated pose (x̂, ŷ, θ̂)?
│   │   └── Dead reckoning: feed noisy encoder speeds into Forward Kinematics ...... [FIXED: R2 + DRY reuse of FK]
│   │
│   ├── Why does the estimated pose drift from the true pose?
│   │   ├── Open-loop integration accumulates every tick's noise (esp. θ error) .... [FIXED: core concept + Demo Q]
│   │   └── What makes drift faster (bias, turns, high σ, narrow 2l, slip)? ........ [FIXED: Demo Q]
│   │
│   ├── Which pose does the robot use for mapping, planning, and control?
│   │   └── Exclusively its estimated pose (est_pose) .............................. [FIXED: brief rule]
│   │
│   └── (Optional Stretch: Lec 7–8) Should we add landmark correction later?
│       └── Only AFTER R1–R4 work completely (EKF vs. Particle Filter, toggleable) . [DECIDED: optional Phase 5 only]
│
├── 5. WORLD MODEL / OCCUPANCY GRID (R3) (What does the robot know about the world?)
│   ├── How is the robot's map represented?
│   │   ├── 2D Occupancy Grid with 3 states: UNKNOWN, FREE, OCCUPIED ............... [FIXED: brief R3 + Lec 5 Slide 17]
│   │   ├── Initial state at t = 0: known walls = OCCUPIED, rest = UNKNOWN ......... [FIXED: brief R3]
│   │   └── What grid cell resolution r (m/cell) balances accuracy & speed? ........ [OPEN: e.g., 0.20 m → 60×40 cells]
│   │
│   ├── How do sensor rays update the occupancy grid?
│   │   ├── From which pose are rays placed onto the grid? ......................... [FIXED: est_pose (not true_pose!)]
│   │   ├── Which cells along a ray become FREE vs. OCCUPIED vs. stay UNKNOWN? ..... [FIXED: pass-through=FREE, hit=OCC, unseen=UNK]
│   │   ├── Which line-tracing algorithm finds the cells along a ray? .............. [OPEN: Bresenham vs. supercover/DDA]
│   │   ├── How do we update cell states under noisy rays? ......................... [DECIDED: Log-odds OC∈[0,1] + 3-state thresholds]
│   │   ├── What exact log-odds weights (l_occ, l_free) and thresholds? ............ [OPEN: e.g., +0.85 / -0.40, thresh 0.35 / 0.65]
│   │   └── Should known static walls stay locked OCCUPIED (never erased by rays)? . [OPEN: recommend yes (lock wall cells)]
│   │
│   └── How does the map account for the robot's physical size (not a point)?
│       ├── Configuration Space (C-space) obstacle inflation (Lec 6 Slide 16) ...... [DECIDED: inflate by robot radius]
│       └── How much safety margin beyond radius R (e.g. R + 0.05m)? ............... [OPEN: tune vs. doorway width!]
│
├── 6. PATH PLANNING & REPLANNING (R4) (How does the robot find a way to the goal?)
│   ├── What inputs does the planner read?
│   │   └── ONLY Robot's C-space grid + est_cell + goal_cell ....................... [FIXED: never reads TrueWorld]
│   │
│   ├── How does the planner treat UNKNOWN cells?
│   │   └── Optimistic (traversable like FREE) vs. slight cost penalty? ............ [OPEN: optimistic so robot explores toward G]
│   │
│   ├── Which planning algorithm(s) do we write from scratch?
│   │   ├── Mode 1 (Primary): Wavefront / BFS from Goal (Lec 6 Slides 21–22) ....... [DECIDED: simple baseline first]
│   │   ├── Mode 2 (Upgrade): 8-connected A* with heuristic (Lec 6 Slide 20) ....... [DECIDED: switchable second mode]
│   │   ├── 4-connected vs. 8-connected movement (and no corner cutting)? .......... [OPEN: 4-conn Wavefront, 8-conn A*]
│   │   └── Optional path smoothing / line-of-sight pruning? ....................... [OPEN: keep simple first, optional later]
│   │
│   ├── When must the robot replan?
│   │   ├── Newly sensed obstacle blocks any remaining cell on current path ........ [FIXED: brief R4]
│   │   └── Also replan on off-path drift > threshold or periodic cooldown? ........ [OPEN: e.g., drift > 0.6m, max 4 Hz]
│   │
│   └── Edge cases & failure handling:
│       ├── What if NO path exists on the belief grid? ............................. [FIXED: stop safely + report NO_PATH, Demo Q]
│       ├── What if drift places est_cell inside an inflated C-space cell? ......... [OPEN: local escape/relax start cell]
│       └── How do we detect Goal Reached (distance threshold around G)? ........... [OPEN: e.g., ‖est − G‖ < 0.25 m]
│
├── 7. MOTION CONTROL (R1 + R4) (How does the robot drive along the planned path?)
│   ├── What contract lets us swap path-following algorithms cleanly (like Planner)?
│   │   └── C6 Controller ABC (`compute(pose, path_xy_m) -> WheelCommand`) ....... [DECIDED: Strategy pattern, mirrors C4 Planner]
│   │
│   ├── Which path-following algorithm do we build first, and why?
│   │   ├── Mode 1 (Default / Primary): SpinAndGoController (aim at next cell) ... [DECIDED: simplest first (~10 lines), hugs cell centers, never cuts corners]
│   │   ├── Mode 2 (Upgrade): LookaheadController (circle radius L_d = 0.40 m) ... [DECIDED: optional smooth-turn upgrade (+5-10 lines) after Mode 1 works]
│   │   └── Note: Neither is from the slides; both bridge Lec 6 path -> Lec 4 IK . [DECIDED: practical glue; DWA skipped]
│   │
│   ├── How do we turn target direction into desired (v, ω)?
│   │   ├── Turn-in-place when heading error |e_θ| is large (> 45°)? ............... [OPEN: avoids wide doorway-clipping arcs]
│   │   ├── Proportional steering ω = k_ω · e_θ and slowed speed near turns/goal? .. [OPEN: tune k_ω, v_max, slow_dist]
│   │   └── Or Dynamic Window Approach (DWA, Lec 6 Slide 45) instead? .............. [DECIDED: skipped for 1-week scope (arc sim + weight tuning too heavy)]
│   │
│   └── How do (v, ω) move the robot?
│       └── Pass (v, ω) → Inverse Kinematics → WheelCommand(φ̇_L, φ̇_R) → TrueWorld FK .. [FIXED: R1]
│
├── 8. SYSTEM LOOP, TOOLS & CODE DESIGN (How do we build & structure it cleanly?)
│   ├── What happens in ONE tick of the system?
│   │   └── Sense → Estimate Pose → Update Map → Plan/Replan → Control & IK → FK ... [FIXED: Sense-Plan-Act, Lec 1 & Demo b]
│   │
│   ├── What language, environment, and minimal libraries?
│   │   └── Python 3.12 + uv + pygame-ce (UI only) + numpy (arrays) + pytest ....... [DECIDED: zero robotics/pathfinding libs]
│   │
│   └── How do we structure the code cleanly for 2 people?
│       ├── Strict OOP + DRY (one Kinematics class reused by World & Odometry) ..... [DECIDED]
│       ├── Exact frozen dataclasses crossing TrueWorld ↔ RobotAgent ............... [OPEN: finalize field names in Phase 0]
│       └── Git workflow & module ownership (Person A vs Person B + swap-tests) .... [DECIDED]
│
└── 9. VISUALIZATION, TESTING & TA DEMO (How do we see, verify, and defend it?)
    ├── What MUST be shown on screen simultaneously? (Demo step a)
    │   ├── True World (walls, hidden obstacles, true pose, sensor rays) ........... [FIXED]
    │   ├── Robot's Map (unknown/free/occupied grid, est pose, planned path) ....... [FIXED]
    │   ├── Layout: side-by-side split view vs. overlay toggle? .................... [OPEN: recommend side-by-side split view]
    │   └── Current random seed visibly displayed on screen ........................ [FIXED]
    │
    ├── What interactive HUD & keyboard controls help debugging and the TA demo?
    │   ├── Pause / 1-Tick Step / Reset / New Seed / Type custom TA seed? .......... [OPEN: CLI `--seed` + in-app keys]
    │   └── Live toggles: Noise Low/Med/High, Planner Wavefront/A*, C-space view? .. [OPEN: hotkeys 1/2/3, P, I, F]
    │
    ├── How do we prove each part works (automated + visual tests)?
    │   └── Unit tests (R1 FK/IK, R2 drift, R3 ray-marking, R4 Wavefront/A*) ....... [DECIDED: pytest + swap-testing]
    │
    └── How do we prepare for the 10-minute TA defense? (Demo step c)
        ├── Reproducible failure case: which seed + noise shows belief ≠ reality? .. [OPEN: pick & document in Phase 5]
        └── Whiteboard rehearsal: can BOTH members explain EVERY equation & module?  [FIXED: brief requirement]
```
