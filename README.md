# Autonomous Delivery Robot Capstone (VGU · Winter 2026/27)

A 2D autonomous differential-drive delivery robot simulation written **100% from scratch** in Python (zero ROS, zero Gazebo, zero SLAM/pathfinding libraries).

> **Academic Integrity Rule:** All source code in `src/` and `tests/` is written manually by our 2-person team. Planning documents and architecture diagrams live in `docs/`.

---

## Documentation & Diagrams

- **[Master Capstone Blueprint](./docs/CAPSTONE_BLUEPRINT.md)** — Requirements (R1–R4), slide-to-code mapping (Lectures 1–6), OOP architecture, phase plan, and TA demo Q&A.
- **[Blank-Canvas Question Tree](./docs/QUESTION_TREE.md)** — First-principles ASCII tree of every `[FIXED]`, `[DECIDED]`, and `[OPEN]` question from scratch.
- **[Programming Guidelines & Git Strategy](./docs/GUIDELINES_AND_GIT.md)** — Simple OOP/DRY coding rules, commit conventions, and our 2-person branch workflow.

### Architecture & Workflow Diagrams *(open in any browser)*
1. [01 — 1-Tick Sense-Plan-Act Architecture & Belief Boundary](./docs/diagrams/01-tick-architecture.html)
2. [02 — Start-to-End Autonomous Delivery Flowchart](./docs/diagrams/02-start-to-end-flowchart.html)
3. [03 — OOP Class Contracts & Ownership](./docs/diagrams/03-oop-class-contracts.html)
4. [04 — 2-Person Phase Roadmap Swimlane](./docs/diagrams/04-two-person-phase-swimlane.html)
5. [05 — 2-Person Git Branch Strategy](./docs/diagrams/05-git-branch-strategy.html)

---

## Quick Start (for Teammates)

1. Clone this repository and read `docs/QUESTION_TREE.md` + `docs/GUIDELINES_AND_GIT.md`.
2. Decide the `[OPEN]` parameters together before starting Phase 0.
3. Never commit directly to `main` — branch off `main`, write clean tests, and cross-review every PR together.
