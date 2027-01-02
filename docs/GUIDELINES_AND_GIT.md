# Simple Programming Guidelines & 2-Person Git Branch Strategy

> Written for a **2-person, 1-week sprint** where **every line of code is hand-typed from scratch** and **both teammates must be able to explain every module** at the TA demo.

---

## Part 1: Simple Programming Guidelines

### 1. Core Design Rules (OOP & DRY)
- **One Responsibility per Class:** Each class owns one job (e.g., `DifferentialDriveModel` only does kinematics math; `PygameRenderer` only draws pixels; `WavefrontPlanner` only finds a grid path).
- **DRY (Don't Repeat Yourself):** Write each robotics equation **once** and reuse it. Both `TrueWorld` and `EncoderOdometry` call the exact same `DifferentialDriveModel`; never copy-paste kinematics formulas into two files.
- **Hard Information Barrier:** `RobotAgent` must **never** import or store a reference to `TrueWorld`. All data crossing between ground truth and robot belief passes through small immutable dataclasses (`WheelCommand`, `EncoderReading`, `ScanReading`).
- **Program to Interfaces:** Planners share one abstract base class (`Planner.plan(mask, start, goal) -> list[Cell] | None`) so switching between Mode 1 (`WavefrontPlanner`) and Mode 2 (`AStarPlanner`) changes **zero** code in `RobotAgent`.

### 2. Physical Units & No Magic Numbers
- **SI Units Everywhere:** All simulation logic uses **metres (`m`)**, **seconds (`s`)**, and **radians (`rad`)**. Always include the unit suffix on physical numeric fields (`x_m`, `y_m`, `width_m`, `height_m`, `theta_rad`, `angle_rad`, `range_m`, `left_rad_s`, `right_rad_s`, `dt_s`).
- **Pixels Live Only in `renderer.py`:** Never multiply by `PIXELS_PER_METER` inside physics, sensors, mapping, or planning.
- **No Scattered Magic Numbers:** Keep tunable parameters (robot dimensions, noise presets, log-odds weights, thresholds) inside `config.py`, never buried inside loops.

### 3. Readability for Both Teammates
- **Short Functions (~20–35 lines max):** If a method does two distinct steps (e.g., ray-cast AND update log-odds), split it into two small named helper methods.
- **Explicit Type Hints Everywhere:** Type every function signature and dataclass field so your teammate instantly knows what goes in and comes out without guessing.
- **Cite the Lecture Slide in Docstrings:** Put a 1-line comment linking math back to the slides (e.g., `# Lec 4 Slide 21: v = r/2 * (w_r + w_l)`). This turns your code into whiteboard study notes for the TA defense.
- **No Global Random State:** Always pass an explicit `np.random.Generator` seeded from the run's `seed` so every run and failure case is 100% reproducible.
- **Fail Loudly, Handle Expected Edge Cases Cleanly:** Raise `ValueError` for invalid inputs (e.g., negative wheel radius), and return `None` cleanly for expected runtime outcomes (e.g., `NO_PATH_FOUND`).
- **Full, Clear Class Names (No Unnecessary Abbreviations):** Deliberately spell out class names so they are never confusing for either teammate (e.g., `Rectangle` instead of `Rect`, `WheelCommand` instead of `WheelCmd`).

### 4. Naming & Style Conventions (PEP 8)
| Item | Style | Example |
|---|---|---|
| Files / Modules | `snake_case.py` | `occupancy_grid.py` |
| Classes / Dataclasses | `PascalCase` | `WavefrontPlanner`, `ScanReading` |
| Functions / Variables | `snake_case` | `compute_wheel_speeds`, `est_pose` |
| Constants | `UPPER_SNAKE_CASE` | `DEFAULT_DT_S`, `UNKNOWN` |
| Private helpers | `_leading_underscore` | `_trace_ray_cells` |

---

## Part 2: Simple 2-Person Git Branch Strategy

Visual diagram: **[05-git-branch-strategy.html](./diagrams/05-git-branch-strategy.html)**

### The Golden Rules (Keep It Dead Simple!)
1. **`main` is always runnable.** Never push broken or half-finished code straight to `main`.
2. **Short-lived feature branches only** (1 branch = 1 small task/phase, merged within 0.5–1 day, avoiding giant 4-day branches that cause merge hell!).
3. **Branch naming convention:**
   - Person A (`R1 + R2 + Sim World`): `feat/a-<topic>` (e.g., `feat/a-kinematics`, `feat/a-true-world`, `feat/a-odometry`, `feat/a-controller`)
   - Person B (`R3 + R4 + Sim UI`): `feat/b-<topic>` (e.g., `feat/b-range-sensor`, `feat/b-occ-grid`, `feat/b-wavefront`, `feat/b-split-ui`)
   - Bug fixes: `fix/<topic>` (e.g., `fix/doorway-inflation`)
   - Shared docs/contracts: `chore/<topic>` (e.g., `chore/phase0-contracts`)
4. **Zero-Conflict Folder Ownership:** Person A edits `src/motion/` and `src/world/`; Person B edits `src/perception/`, `src/planning/`, and `src/ui/`. Only edit `src/core/`, `src/agent/`, or `src/engine/` together during a `CONV` sync checkpoint.
5. **Cross-Review Before Every Merge:** Every PR is reviewed by the *other* teammate (10-minute walkthrough + `uv run pytest` passes) before merging into `main` with a **merge commit** (`--no-ff`) so history stays clear.

### Simple Commit Message Format
Use short, clear prefixes:
- `feat: add differential drive forward and inverse kinematics`
- `fix: preserve turn curvature when clamping max wheel speeds`
- `test: add wavefront blocked-corridor and no-path unit tests`
- `refactor: extract bresenham ray tracer into helper method`
- `docs: record failure demo seed and drift parameters`

### Daily Git Routine (5 Commands You Actually Need)
```bash
# 1. Start a new task from latest main
git checkout main && git pull origin main
git checkout -b feat/a-kinematics

# 2. Commit small working chunks with tests passing
git add <files>
git commit -m "feat: implement forward and inverse kinematics (R1)"

# 3. Sync with main if teammate merged new contracts/helpers
git fetch origin
git merge origin/main

# 4. Push branch and open Pull Request for teammate review
git push -u origin feat/a-kinematics

# 5. After teammate approves & merges PR, switch back and clean up
git checkout main && git pull origin main
git branch -d feat/a-kinematics
```

### Milestone Tags on `main`
Tag key integration gates on `main` so you can always roll back to a working demo before trying risky upgrades:
- `p0-contracts`: Shared `C0-C5` contracts (`types.py`, `config.py`, `interfaces.py`) and `uv` setup done (`CONV 1`)
- `v0.1-wave1`: Wave 1 parallel foundations merged by both teammates (FK/IK, Maps, Encoders, RangeSensor, OccGrid, Split UI)
- `v0.2-integrated`: Full `SimulationEngine` + `RobotAgent` loop wired end-to-end (`CONV 4` + `S1`)
- `v1.0-demo`: Full R1–R4 autonomous delivery + live drag goal + swap-tests + failure seed ready for TA demo (`CONV 5`)
