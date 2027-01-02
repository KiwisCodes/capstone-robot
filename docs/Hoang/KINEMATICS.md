# Kinematics Explained (R1)

Study notes for [`src/motion/kinematics.py`](../../src/motion/kinematics.py), in plain words, for the TA demo.
Lecture source: Lec 4 (Slides 14, 17–21).

| Function | Question it answers |
|---|---|
| `forward_kinematics(cmd)` | The wheels turn this fast. How is the robot moving? |
| `inverse_kinematics(v, omega)` | I want the robot to move like this. How fast must each wheel turn? |
| `step_pose(pose, cmd)` | After one tick (`SimulationConfig.dt_s` seconds) at these wheel speeds, where is the robot? |

None of them knows about the goal. Choosing where to go is the controller's job:

```text
goal → planner → path → controller → (v, ω) → inverse_kinematics → wheel speeds → step_pose → new pose
```

## Symbols

| Symbol | Meaning | Value / unit |
|---|---|---|
| $\dot\varphi_L, \dot\varphi_R$ | left / right wheel speed | rad/s |
| $r$ | wheel radius | 0.05 m |
| $l$ | robot centre to **one** wheel (half the axle) | 0.15 m |
| $v$ | forward speed of the robot centre | m/s |
| $\omega$ | turn rate, positive = left (counter-clockwise) | rad/s |
| $\theta$ | heading, counter-clockwise from +x | rad |

---

## 1. Deriving the inverse kinematics

### Step 1: wheel turning → wheel driving

A wheel of radius $r$ turning at $\dot\varphi$ rolls along the floor at $r\dot\varphi$ (assuming no slip). So the ground speeds are:

$$s_L = r\dot\varphi_L, \qquad s_R = r\dot\varphi_R$$

### Step 2: what ground speed does each wheel need?

Split the motion into two parts:

- **Driving forward at $v$:** both wheels move at $v$.
- **Turning left at $\omega$:** each wheel is a distance $l$ from the centre, so it moves on a circle at speed $l\omega$. The right wheel goes forward ($+l\omega$) and the left wheel goes backward ($-l\omega$).

Add the two parts:

$$s_R = v + l\omega, \qquad s_L = v - l\omega$$

This matches intuition: to turn left, the right wheel must go faster.

### Step 3: put them together

Replace $s$ with $r\dot\varphi$ and divide by $r$:

$$\boxed{\dot\varphi_R = \frac{v + l\omega}{r}, \qquad \dot\varphi_L = \frac{v - l\omega}{r}}$$

That is `inverse_kinematics`.

### Getting the forward formulas from the same two lines

Start again from $r\dot\varphi_R = v + l\omega$ and $r\dot\varphi_L = v - l\omega$.

- **Add them:** the $l\omega$ terms disappear, leaving $r(\dot\varphi_R + \dot\varphi_L) = 2v$
- **Subtract them:** the $v$ terms disappear, leaving $r(\dot\varphi_R - \dot\varphi_L) = 2l\omega$

$$v = \frac{r}{2}(\dot\varphi_R + \dot\varphi_L), \qquad \omega = \frac{r}{2l}(\dot\varphi_R - \dot\varphi_L)$$

So $v$ comes from the **average** of the wheels, and $\omega$ comes from their **difference**.

### Worked example

We want $v = 0.5$ m/s and $\omega = 0.667$ rad/s (a gentle left curve):

$$\dot\varphi_R = \frac{0.5 + 0.15 \times 0.667}{0.05} = 12 \qquad \dot\varphi_L = \frac{0.5 - 0.15 \times 0.667}{0.05} = 8$$

| Wheels (L, R) in rad/s | $v$ (m/s) | $\omega$ (rad/s) | Motion |
|---|---|---|---|
| (10, 10) | 0.5 | 0 | straight |
| (−10, 10) | 0 | +3.333 | spins left in place |
| (8, 12) | 0.5 | +0.667 | curves left |
| (12, 8) | 0.5 | −0.667 | curves right |
| (0, 10) | 0.25 | +1.667 | pivots on the left wheel |

### Why is the input $(v, \omega)$ and not a goal in metres?

- **A goal doesn't determine the wheel speeds.** A point 2 m ahead can be reached slowly, quickly, straight or in a curve. A given $(v, \omega)$ has exactly one answer.
- **The robot can't slide sideways.** To reach a point on its left it must turn and then drive, or follow an arc. Choosing between those is a decision, not a formula, so it belongs to the controller.

---

## 2. Why `step_pose` uses `theta_mid`

### The basic idea

Moving a distance $d$ in direction $\theta$ changes the position by $d\cos\theta$ in x and $d\sin\theta$ in y.

In one tick the robot drives $d = v\,\Delta t$. But it also **turns** during the tick, so it has many headings and the formula only has room for **one**. Which one represents the whole tick best?

### The average heading

The heading changes from $\theta$ to $\theta + \omega\Delta t$. The wheel speeds are constant during a tick, so it changes at a **steady rate**, and the average is halfway:

$$\theta_{mid} = \frac{\theta + (\theta + \omega\Delta t)}{2} = \theta + \frac{\omega\Delta t}{2}$$

$$x' = x + v\cos(\theta_{mid})\,\Delta t, \qquad y' = y + v\sin(\theta_{mid})\,\Delta t, \qquad \theta' = \text{wrap}(\theta + \omega\Delta t)$$

### Why not the start, the end, or slightly above the middle?

Say the robot turns from 0° to 10° in one tick:

| Heading used | Problem |
|---|---|
| 0° (start) | too far right: the robot was already past 0° almost the whole time |
| 6° (slightly above) | too far left: 60% of the tick was below 6°, only 40% above |
| 10° (end) | too far left: it only reached 10° at the last instant |
| **5° (middle)** | **balanced: half the tick below, half above** |

It is like a car speeding up steadily from 0 to 100 km/h in one hour: it covers 50 km, so 50 km/h is the speed that represents the hour.

### Check it on a big turn

Drive 1 m while turning 90° left, starting at (0, 0) and facing 0°:

| Heading used | End point |
|---|---|
| start, 0° | (1, 0) |
| **middle, 45°** | **(0.71, 0.71)** |
| end, 90° | (0, 1) |
| true curve | (0.64, 0.64) |

The middle gets the **direction** exactly right. The distance is slightly too long because we replace the curve with a straight step.

With our settings the turn per tick is much smaller. At wheels (8, 12) and $\Delta t$ = 0.05 s, one tick turns about 1.9°:

- **Middle heading:** each step is only about 0.005% too long.
- **Start or end heading:** each step points about 1° wrong, always to the same side. The robot ends up about 1.7 cm off for every metre between start and finish, even with perfect sensors.

### `theta_mid` is only used for the position

| Question | Value used |
|---|---|
| Which direction did it move this tick? | `theta_mid` |
| Where is it facing now? | the full turn, `theta + omega * time_step` |

Each tick starts from the pose where the last one ended:

```text
Tick 1: starts facing  0°, turns 10° → moves along  5°, ends facing 10°
Tick 2: starts facing 10°, turns 10° → moves along 15°, ends facing 20°
Tick 3: starts facing 20°, turns 10° → moves along 25°, ends facing 30°
```

### It is not noise

Using 5° for a 0° → 10° turn is a calculation we choose, and it gives the same answer every time. Noise comes from the encoders measuring wheel speed wrongly, and that is what makes the estimated pose drift.

---

## 3. Why `wrap_angle`

190° and −170° are the same direction. Without wrapping, $\theta$ keeps growing as the robot spins, and the controller could see an error of 350° and turn almost a full circle instead of 10° the other way.

`atan2(sin(theta), cos(theta))` turns the angle into a point on a circle, then asks for the angle of that point. The answer is always between −π and π (−180° and 180°):

```text
190° → -170°
400° →   40°
 30° →   30°   (already fine)
```

`atan2` takes y first, so it is `atan2(sin, cos)`.

---

## 4. Answers for the TA

- **How do you get the inverse kinematics?** "Each wheel needs the forward speed $v$, plus or minus $l\omega$ for the turn. Dividing by the wheel radius turns ground speed into wheel speed."
- **Why the middle heading?** "The robot turns at a constant rate during a tick, so its average heading is the middle one. I use that one heading to represent the whole tick."
- **Who decides where the robot goes?** "The controller. Kinematics only converts and calculates."
