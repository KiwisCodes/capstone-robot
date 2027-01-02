# KiwisCodes Concept & Learning Visuals

This folder holds self-contained HTML explanations (plus matching 2x PNG previews for PR descriptions) created while learning concepts and designing each branch (mirrors `docs/Hoang/`).

## Folder Convention for Feature Branches

Every branch that produces new concept visuals puts them in its own subfolder:

```text
docs/kiwiscodes/
├── README.md
└── <branch-short-name>/
    ├── 01-<topic>.html
    ├── 02-<topic>.html
    └── previews/
        ├── 01-<topic>.png
        └── 02-<topic>.png
```

Rules:
- Keep official architecture and UML diagrams in `docs/diagrams/` (and UI prototypes in `docs/ui-prototype.html`).
- Keep zero em-dashes in all HTML and Markdown files.
- Commit both the `.html` source and matching `previews/*.png` so teammates can review visuals straight inside GitHub PRs and open the HTML locally.

## Branch Index

### `s0-setup-contracts/` (branch: `feat/shared-s0-setup-contracts`)

| # | Visual | Preview | Covers |
| :--- | :--- | :--- | :--- |
| 01 | [01-configuration-space.html](./s0-setup-contracts/01-configuration-space.html) | [PNG](./s0-setup-contracts/previews/01-configuration-space.png) | Configuration Space formulas (Lec 6 Slide 16), Workspace vs. Dynamic Window, and `OccupancyGrid` ownership |
| 02 | [02-axle-and-lookahead.html](./s0-setup-contracts/02-axle-and-lookahead.html) | [PNG](./s0-setup-contracts/previews/02-axle-and-lookahead.png) | `half_axle_length_m` (`l = 0.15 m`, full track `2l = 0.30 m`) and initial lookahead concept |
| 03 | [03-encoder-and-noise.html](./s0-setup-contracts/03-encoder-and-noise.html) | [PNG](./s0-setup-contracts/previews/03-encoder-and-noise.png) | Slotted wheel encoder mechanics, systematic bias vs. Gaussian noise, and the 2 noisy sensors |
| 04 | [04-waypoints-and-lookahead.html](./s0-setup-contracts/04-waypoints-and-lookahead.html) | [PNG](./s0-setup-contracts/previews/04-waypoints-and-lookahead.png) | Grid cells to waypoints, sliding lookahead circle (`t1 -> t2 -> t3`), `L_d` tradeoff, and lecture origin |
| 05 | [05-simulation-state-machine.html](./s0-setup-contracts/05-simulation-state-machine.html) | [PNG](./s0-setup-contracts/previews/05-simulation-state-machine.png) | Audited 5-state `SimulationState` lifecycle (`IDLE`, `RUNNING`, `PAUSED`, `GOAL_REACHED`, `NO_PATH_FOUND`) |
| 06 | [06-turn-threshold-steps.html](./s0-setup-contracts/06-turn-threshold-steps.html) | [PNG](./s0-setup-contracts/previews/06-turn-threshold-steps.png) | Step-by-step `turn_threshold_rad` (`45°` vs. `10°` vs. `90°`) and top-down spin/drive cone |
| 07 | [07-snapshot-and-belief-layers.html](./s0-setup-contracts/07-snapshot-and-belief-layers.html) | [PNG](./s0-setup-contracts/previews/07-snapshot-and-belief-layers.png) | `known_walls` vs. `hidden_obstacles` and the 3 stacked belief-map layers (`grid_states`, mask, `path`) |
| 08 | [08-noise-presets-log-odds-fov.html](./s0-setup-contracts/08-noise-presets-log-odds-fov.html) | [PNG](./s0-setup-contracts/previews/08-noise-presets-log-odds-fov.png) | To-scale Gaussian curves for `LOW`/`MEDIUM`/`HIGH`, `180°` FOV, and optional probability meter |

### `b1-range-sensor/` (branch: `feat/b-range-sensor`)

| # | Visual | Preview | Covers |
| :--- | :--- | :--- | :--- |
| 01 | [01-unit-circle-and-beam-angles.html](./b1-range-sensor/01-unit-circle-and-beam-angles.html) | [PNG](./b1-range-sensor/previews/01-unit-circle-and-beam-angles.png) | Y-up CCW unit circle (`0 rad` = `+X` right), `-90°` right to `+90°` left, and `world_angle = theta_rad + rel_angle` |
| 02 | [02-cast-ray-footsteps.html](./b1-range-sensor/02-cast-ray-footsteps.html) | [PNG](./b1-range-sensor/previews/02-cast-ray-footsteps.png) | Visual walkthrough of `_cast_ray()`: `(dx, dy)` triangle, stepping into a rectangle (HIT), and max-range miss |
