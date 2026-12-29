## Summary
<!-- Briefly describe what this PR implements or fixes. -->
- **Phase / Requirement:** <!-- e.g., Phase 1 · R1 Kinematics / Phase 3 · R3 Occupancy Grid -->
- **Owner:** <!-- Person A / Person B -->
- **What changed:**
  -

## Lecture Slide & Concept Reference
<!-- Cite the lecture slide(s) or equations implemented here so both teammates can defend them on the whiteboard. -->
- **Slides / Formulas:** <!-- e.g., Lec 4 Slide 21 (Differential Drive FK/IK) -->

## Mandatory Checklist (Fill Before Requesting Review)
- [ ] **From scratch:** Zero robotics, SLAM, or pathfinding libraries used (only `pygame-ce` / `numpy` / stdlib).
- [ ] **OOP & DRY:** Clean single-responsibility classes; no duplicated physics or kinematics formulas.
- [ ] **SI Units:** All simulation math uses metres (`m`), seconds (`s`), and radians (`rad`); pixels exist only in `renderer.py`.
- [ ] **Belief Barrier:** `RobotAgent` and `Planner` have zero references to `TrueWorld`.
- [ ] **Reproducibility:** Seeded RNG passed explicitly (no global random state).
- [ ] **Tests & Checks:** `uv run pytest` passes locally (including unit tests for new behavior).
- [ ] **Walkthrough Ready:** I can explain every line to my teammate in a quick review walkthrough.

## How to Test / Demo
<!-- Exact steps or seed/command for your teammate to verify this PR locally. -->
```bash
uv run pytest
```
- Visual check (if applicable): <!-- e.g., run with seed 42, toggle planner P, drag goal G -->
