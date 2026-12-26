---
title: Calculus for Robotics
description: "Slopes and sums as a robot uses them, taught at three depths: speed as the slope of position, smooth moves and the Jacobian, and the simulation errors, equations of motion and optimisation behind real controllers."
tags:
  - mathematics
  - calculus
  - differential-equations
  - optimization
  - dynamics
type: concept
level: beginner
depths:
  - beginner
  - intermediate
  - advanced
subfield:
  - mathematics
status: draft
author: Jordan_Smith
date: 2025-05-02
related:
  - "[[Linear_Algebra_for_Robotics]]"
  - "[[Torque_and_Force_Calculations]]"
  - "[[Jacobian_Matrix]]"
  - "[[Optimization]]"
  - "[[Trajectory_Planning]]"
key_takeaways:
  - "A derivative is a slope: how fast one thing changes when another does. An integral is a running total."
  - "The Jacobian is a table of slopes, one column per joint."
  - "How you step through time in a simulation matters as much as the equations you simulate."
sources:
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
  - "Tedrake, R. (2026). Underactuated Robotics: Algorithms for Walking, Running, Swimming, Flying, and Manipulation. https://underactuated.csail.mit.edu/"
---

# Calculus for Robotics

**The question:** how does a robot know how fast it is moving, where it will be next, and which small change will help?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | Read speed from a position graph, and distance from a speed graph | Dividing and multiplying |
| [Intermediate](#intermediate-use-it) | Design a smooth joint move, and build a Jacobian by taking slopes | Algebra, sine and cosine |
| [Advanced](#advanced-derive-it) | Explain why simulations blow up, derive an equation of motion, and reach a target by following slopes | The intermediate section, matrices |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Calculus* is Latin for "small pebble", the kind Romans used for counting, and a diminutive of *calx*, "limestone". Doctors still call a kidney stone a *calculus*. The name fits: calculus cuts change into tiny pieces and counts them up. *Derivative* is from Latin *derivare*, "to draw off a stream" (*rivus*, "brook"): the speed is drawn off from the position. *Integral* is from *integer*, "whole": the pieces made whole again.

---

## Beginner: feel it

### Speed is a slope

**Try this.** Slide your hand across a table: start slowly, go fast in the middle, stop gently. Now imagine a graph of where your hand was at each moment.

![Animation: a dot follows a position curve while its tangent line tilts. Below, another dot traces the speed](slope_is_speed.svg)

Where the top curve is **steep**, your hand is fast. Where it is **flat**, your hand is still. The bottom graph is nothing but the steepness of the top one.

**With numbers.** The hand is at 0.20 m, and a fifth of a second later it is at 0.26 m:

$$
\text{speed} = \frac{\text{change in position}}{\text{change in time}} = \frac{0.26 - 0.20}{0.2} = 0.3 \text{ m/s}
$$

That is the *average* over a fifth of a second. Take a shorter and shorter time, and you get the speed at one instant. That is a **derivative**.

### Distance is an area

Now run it backwards. You know the speed at every moment. How far did you go?

At a steady speed, distance is speed times time, which is the area of a rectangle. If the speed changes, cut the time into thin slices, treat each one as steady, and add up the rectangles.

![Speed against time filled with 5 wide bars, then with 20 narrow bars that nearly fit](area_is_distance.svg)

Thinner slices fit better. Slice finely enough and the total is exact. That is an **integral**.

**Slopes and sums undo each other.** Position to speed is a slope. Speed back to position is a sum.

### Why robots care: drift

A phone or drone can feel acceleration, and add it up to get speed, then add again to get position. But a sensor is never perfect, and the sum adds up the mistakes too.

![A tiny constant sensor error becomes an 18 metre position error after one minute](drift_from_a_small_error.svg)

The error here is about one thousandth of gravity. After a minute the robot is wrong about its position by 18 metres. That is why robots also look around, with cameras or satellites, to correct themselves.

**Check yourself**

1. A position graph is flat, then climbs in a straight line. What was the robot doing?
2. A wheel robot drives at 0.5 m/s for 4 s, then at 0.2 m/s for 5 s. How far does it go?
3. In the drift picture, the error at 30 s is 4.5 m. Why is it 18 m at 60 s, and not 9 m?

> [!success]- Answers
> 1. Standing still, then moving at a steady speed.
> 2. 0.5 × 4 + 0.2 × 5 = 3 m. You just added two rectangles.
> 3. The error in *speed* keeps growing as well, so the position error grows faster and faster. Twice the time gives four times the error.

**Stop here** if you wanted the picture. **Go on** if you want to design a motion.

---

## Intermediate: use it

### The rules you need

| Function | Its derivative | Where a robot meets it |
|---|---|---|
| $t^n$ | $n\,t^{n-1}$ | Smooth moves built from powers of time |
| $\sin q$ | $\cos q$ | Where a turning link puts the hand |
| $\cos q$ | $-\sin q$ | The same |
| $f(g(t))$ | $f'(g)\,g'(t)$ | The **chain rule**: joints depend on time, the hand depends on joints |

A dot means "derivative with respect to time": $\dot q$ is joint speed and $\ddot q$ is joint acceleration.

### Design a smooth move

A joint must turn 90° ($\Delta = 1.571$ rad) in $T = 2$ s, starting and stopping at rest. A cubic does it:

$$
q(t) = \Delta\,(3s^2 - 2s^3), \qquad s = \frac{t}{T}
$$

Take the slope once for speed, and again for acceleration:

$$
\dot q = \frac{6\Delta}{T}\,s(1 - s), \qquad \ddot q = \frac{6\Delta}{T^2}\,(1 - 2s)
$$

![Angle, speed and acceleration of the move, each curve the slope of the one above](smooth_move.svg)

Read the limits off the graph. The top speed is $1.5\,\Delta/T = 1.18$ rad/s, halfway through. The highest acceleration is $6\Delta/T^2 = 2.36$ rad/s², at both ends. If the motor can't deliver those, make $T$ longer.

### The Jacobian is a table of slopes

For the two-link arm in [[Linear_Algebra_for_Robotics|Linear Algebra]] and [[Torque_and_Force_Calculations|Torque]], the hand is at

$$
x = L_1 \cos q_1 + L_2 \cos(q_1 + q_2), \qquad y = L_1 \sin q_1 + L_2 \sin(q_1 + q_2)
$$

A **partial derivative** asks how much the hand moves if you turn *one* joint a little and freeze the other. Do that for each joint, and stack the answers as columns:

$$
J = \begin{bmatrix} \dfrac{\partial x}{\partial q_1} & \dfrac{\partial x}{\partial q_2} \\[2ex] \dfrac{\partial y}{\partial q_1} & \dfrac{\partial y}{\partial q_2} \end{bmatrix}
= \begin{bmatrix} -L_1 \sin q_1 - L_2 \sin(q_1 + q_2) & -L_2 \sin(q_1 + q_2) \\ L_1 \cos q_1 + L_2 \cos(q_1 + q_2) & L_2 \cos(q_1 + q_2) \end{bmatrix}
$$

![The arm with its forearm up. Each joint, turned alone, pushes the hand along one arrow](jacobian_columns.svg)

Each column is an arrow you can see. A joint can only swing the hand at right angles to the line from that joint to the hand.

The chain rule puts the two together. The hand's velocity is $\dot{\mathbf{x}} = J\,\dot{\mathbf{q}}$: slopes with respect to the joints, times the joints' own speeds.

```mermaid
flowchart LR
    T["time t"] -->|"joint speed"| Q["joint angles q"]
    Q -->|"Jacobian J"| X["hand position x"]
    T -.->|"hand velocity = J × joint speed"| X
```

**Check yourself**

1. The motor's top speed is 1 rad/s. What is the shortest time for the 90° cubic move?
2. With the forearm up ($q_1 = 0$, $q_2 = 90°$, links 0.4 m and 0.3 m), work out $J$ and compare it with the arrows in the figure.
3. Look at the acceleration graph at $t = 0$. The arm was at rest just before. What does it feel?

> [!success]- Answers
> 1. The top speed is $1.5\Delta/T$, so $T = 1.5 \times 1.571 / 1 = 2.36$ s.
> 2. $J = \begin{bmatrix} -0.3 & -0.3 \\ 0.4 & 0 \end{bmatrix}$. Its columns are the two arrows.
> 3. A sudden jump from 0 to 2.36 rad/s², which it feels as a jerk. A fifth-order polynomial (a *quintic*) can start and end with zero acceleration too.

**Stop here** if you can now plan a move and build a Jacobian. **Go on** if you want to simulate and optimise.

---

## Advanced: derive it

### Slopes on a computer

A computer cannot take a limit, so it uses a small step $h$. Taylor's theorem says what that costs:

$$
f(x + h) = f(x) + h f'(x) + \tfrac{h^2}{2} f''(x) + \tfrac{h^3}{6} f'''(x) + \dots
$$

- **Forward difference:** $\dfrac{f(x+h) - f(x)}{h} = f'(x) + O(h)$
- **Central difference:** $\dfrac{f(x+h) - f(x-h)}{2h} = f'(x) + O(h^2)$, because the $f''$ terms cancel

![Error of forward and central differences against step size. Both improve, then get worse as rounding takes over](step_size_error.svg)

Smaller is not always better. Subtracting two nearly equal numbers loses digits, and dividing by a tiny $h$ magnifies the loss. Good steps are near $10^{-8}$ for forward and $10^{-5}$ for central differences, when values are close to 1 in size. Automatic differentiation, as in JAX or PyTorch, applies the chain rule exactly and avoids the choice.

### Stepping through time

A simulator repeats "new state = old state + slope × step". The order of the updates decides whether it stays honest. Take a mass on a spring, scaled so that $\dot x = v$ and $\dot v = -x$, with energy proportional to $E = x^2 + v^2$.

**Explicit Euler** uses the old values for both updates:

$$
E_{k+1} = (x + hv)^2 + (v - hx)^2 = (1 + h^2)(x^2 + v^2) = (1 + h^2)\,E_k
$$

The cross terms cancel, and energy grows by the same factor *every step*, for *any* step size. **Semi-implicit Euler** updates $v$ first and uses the new $v$ to update $x$. It costs the same, and the energy only wobbles around the true value.

![Energy over five swings. Explicit Euler ends with almost five times too much](energy_of_integrators.svg)

That is why physics engines for robots build on semi-implicit or implicit methods rather than explicit Euler.

### An equation of motion

Let one link turn about a joint, with inertia $I$ about that joint, mass $m$, and centre of mass at distance $l$. Measure $q$ from level. The Lagrangian is kinetic minus potential energy:

$$
\mathcal{L} = \tfrac{1}{2} I \dot q^2 - m g l \sin q
$$

The Euler-Lagrange equation then needs only derivatives:

$$
\frac{d}{dt}\frac{\partial \mathcal{L}}{\partial \dot q} - \frac{\partial \mathcal{L}}{\partial q} = \tau
\quad\Longrightarrow\quad I \ddot q + m g l \cos q = \tau
$$

The second term is the holding torque from [[Torque_and_Force_Calculations|the torque note]]: largest when the arm is level, zero when it is vertical. Two links work the same way, with more algebra.

### Reaching by following slopes

Which joint angles put the hand at $\mathbf{x}^*$? Minimise the squared miss:

$$
C(\mathbf{q}) = \tfrac{1}{2} \lVert \mathbf{x}(\mathbf{q}) - \mathbf{x}^* \rVert^2, \qquad \nabla C = J^T(\mathbf{x} - \mathbf{x}^*)
$$

The gradient is the chain rule again, and it is what trains a neural network. **Gradient descent** steps along $-\nabla C$. **Gauss-Newton** replaces the hand's path by its straight-line approximation and solves $J\,\Delta\mathbf{q} = \mathbf{x}^* - \mathbf{x}$ at each step.

![Attempts at reaching a target, with the distance left after each step](reaching_by_slopes.svg)

Near the answer, the number of correct digits roughly doubles with each step. Far from it, or near a [[Singularities|singularity]], a full step can overshoot wildly. Real solvers shorten or damp it.

### Verify it

Install with `pip install numpy`.

```python
import numpy as np

L1, L2 = 0.4, 0.3
def hand(q):
    return np.array([L1*np.cos(q[0]) + L2*np.cos(q[0]+q[1]), L1*np.sin(q[0]) + L2*np.sin(q[0]+q[1])])
def jacobian(q):
    s1, c1, s12, c12 = np.sin(q[0]), np.cos(q[0]), np.sin(q[0]+q[1]), np.cos(q[0]+q[1])
    return np.array([[-L1*s1 - L2*s12, -L2*s12], [L1*c1 + L2*c12, L2*c12]])

# 1. The Jacobian by hand against central differences, at 1,000 random poses
def numeric(q, h=1e-5):
    return np.column_stack([(hand(q + h*e) - hand(q - h*e)) / (2*h) for e in np.eye(2)])
rng = np.random.default_rng(0)
print("Jacobian agrees   ", all(np.allclose(jacobian(q), numeric(q), atol=1e-9) for q in rng.uniform(-3, 3, (1000, 2))))

# 2. The smooth move: numerical peaks of speed and acceleration
t = np.linspace(0, 2, 2001); s = t / 2; q = np.pi/2 * (3*s**2 - 2*s**3)
speed = np.gradient(q, t, edge_order=2); acc = np.gradient(speed, t, edge_order=2)
print("peaks             ", speed.max().round(2), "rad/s,", acc.max().round(2), "rad/s^2")

# 3. Energy after five swings of a spring
def energy(step, h=0.05):
    x, v = 1.0, 0.0
    for _ in range(round(10*np.pi / h)):
        x, v = step(x, v, h)
    return x*x + v*v
print("explicit Euler    ", round(energy(lambda x, v, h: (x + h*v, v - h*x)), 2))
print("semi-implicit     ", round(energy(lambda x, v, h: (x + h*(v - h*x), v - h*x)), 2))

# 4. Reach a target with Gauss-Newton
q, goal = np.array([0.1, 1.2]), np.array([0.2, 0.5])
for k in range(5):
    print(f"step {k}: miss = {1000*np.linalg.norm(goal - hand(q)):.3f} mm")
    q = q + np.linalg.solve(jacobian(q), goal - hand(q))
```

Expected output:

```
Jacobian agrees    True
peaks              1.18 rad/s, 2.35 rad/s^2
explicit Euler     4.8
semi-implicit      1.0
step 0: miss = 326.595 mm
step 1: miss = 128.605 mm
step 2: miss = 13.120 mm
step 3: miss = 0.285 mm
step 4: miss = 0.000 mm
```

The peak acceleration prints as 2.35, not the exact 2.36. That is the step-size error from the start of this section, showing up in practice.

### Where it breaks

- **Noise.** A slope magnifies jitter. An encoder with 0.001 rad steps, read every millisecond, reports speed in jumps of 1 rad/s. Filter it, or estimate speed with a [[Kalman_Filter]].
- **Contact.** When a foot hits the floor, velocity jumps and has no derivative at that instant. Simulators need special contact models.
- **Wrap-around.** An angle that passes from 359° to 0° has not moved at −359° per step. Take the shortest difference first.
- **Local answers.** Following slopes downhill finds *a* valley, not always the deepest one.

### Where calculus goes next

| Idea | In one line | Note |
|---|---|---|
| Linearisation | Replace curved dynamics by their slopes at one point: $\delta\dot{\mathbf{x}} = A\,\delta\mathbf{x} + B\,\delta\mathbf{u}$ | [[State_Space_Representation]] |
| Lyapunov stability | If an energy-like function always decreases, the system settles | [[Stability]] |
| Optimal control | Minimise a cost over a whole motion, not one point | [[Optimal_Control]] |
| Calculus on rotations | Slopes where adding does not make sense | [[Lie_Groups]] |

**Check yourself**

1. In the spring example, how much does explicit Euler inflate the energy after five swings if you halve the step to $h = 0.025$?
2. Why does the central difference beat the forward one, even though both use two samples?
3. Where does $\nabla C = J^T(\mathbf{x} - \mathbf{x}^*)$ point if the arm is straight and the target lies directly beyond the hand?

> [!success]- Answers
> 1. Energy grows by $(1 + h^2)^{10\pi/h} \approx e^{10\pi h}$. For $h = 0.05$ that is about 4.8. For $h = 0.025$ it is about 2.2. Halving the step takes the square root of the growth, but does not stop it.
> 2. Its samples sit evenly on both sides of the point, so the $f''$ errors are equal and opposite, and cancel.
> 3. Nowhere: it is zero. The miss lies along the lost direction, where $J^T$ gives nothing. The method is stuck even though it has not arrived.

---

## Where to go next

- **Backward:** [[Linear_Algebra_for_Robotics|Linear Algebra]] uses the same arm.
- **Sideways:** [[Probability_and_Statistics_for_Robotics]], [[Optimization_for_Robotics]]
- **Forward:** [[Jacobian_Matrix]], [[Trajectory_Planning]], [[Dynamics]]

**Books:** James Stewart, *Calculus*. Michael Spivak, *Calculus on Manifolds*. Jorge Nocedal and Stephen Wright, *Numerical Optimization*. Russ Tedrake, *Underactuated Robotics* (free online).
