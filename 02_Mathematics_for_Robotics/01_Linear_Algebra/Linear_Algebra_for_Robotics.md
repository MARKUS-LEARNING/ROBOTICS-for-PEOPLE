---
title: Linear Algebra for Robotics
description: "Vectors and matrices as a robot uses them, taught at three depths: arrows and moving grids, working equations for frames and joint speeds, and the singular value decomposition that explains when a robot arm gets stuck."
tags:
  - mathematics
  - linear-algebra
  - vectors
  - matrices
  - spatial-math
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
  - "[[Rotation_Matrix]]"
  - "[[Homogeneous_Transformation]]"
  - "[[Jacobian_Matrix]]"
  - "[[Torque_and_Force_Calculations]]"
  - "[[Lie_Groups]]"
key_takeaways:
  - "A vector is a move. A matrix is a rule that moves every point of space at once, and it is fixed by where the basis arrows land."
  - "Solving Ax = b runs the rule backwards: which input gives the output I want?"
  - "Singular values say how much a matrix stretches each direction. When one reaches zero, that direction is lost."
sources:
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
  - "Toomer, G. J. (2008). Al-Khwarizmi, in Complete Dictionary of Scientific Biography. https://mathshistory.st-andrews.ac.uk/DSB/Al-Khwarizmi.pdf"
---

# Linear Algebra for Robotics

**The question:** how does a robot turn "the cup is there" into "move my joints like this"?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | Picture vectors and matrices, and see why some moves cannot be undone | Adding and multiplying |
| [Intermediate](#intermediate-use-it) | Change frames, and solve for joint speeds by hand | Sine and cosine |
| [Advanced](#advanced-derive-it) | Derive the singular value decomposition and tame an arm near a singularity | Eigenvalues, derivatives |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Algebra* is from Arabic *al-jabr* (الجبر), "the restoring", from the root *j-b-r* (ج ب ر). The word comes from the title of a book written in Baghdad around 820 by al-Khwārizmī, whose own name gave us *algorithm*. In his book *al-jabr* means moving a subtracted term to the other side to make it whole. The same word was used for setting broken bones, and *algebrista* once meant "bonesetter" in Spanish. *Linear* is from Latin *linea*, "line"; *vector* from *vehere*, "to carry"; *matrix* from *mater*, "mother", hence "womb", the thing that produces others.

---

## Beginner: feel it

### A vector is a move

"Three steps right, two steps up" is a vector. Write it as a column:

$$
\begin{bmatrix} 3 \\ 2 \end{bmatrix}
$$

You can do two things with moves:

- **Add them.** Do one, then the other. $(3, 2)$ then $(1, -1)$ takes you to $(4, 1)$.
- **Scale them.** Twice $(3, 2)$ is $(6, 4)$: the same direction, twice as far.

A robot stores almost everything this way: where a cup is, how fast a wheel turns, how hard a joint pushes.

### A matrix moves everything at once

Picture a sheet of graph paper. Now turn it, stretch it or slant it, keeping the lines straight and the origin still. A **matrix** is the rule for that change.

You only need to know where two arrows land: "one step right" and "one step up". Everything else follows.

![A square grid before and after a matrix is applied. The right arrow lands at (1, 1) and the up arrow at (-1, 1)](matrix_moves_the_grid.svg)

In the picture, *right* lands at $(1, 1)$ and *up* lands at $(-1, 1)$. Those two landing places are the columns of the matrix:

$$
A = \begin{bmatrix} 1 & -1 \\ 1 & 1 \end{bmatrix}
$$

Where does the point $(2, 1)$ go? It was "2 rights and 1 up", so it is now 2 of the new rights and 1 of the new up:

$$
2 \begin{bmatrix} 1 \\ 1 \end{bmatrix} + 1 \begin{bmatrix} -1 \\ 1 \end{bmatrix} = \begin{bmatrix} 1 \\ 3 \end{bmatrix}
$$

That is all matrix multiplication is.

Here is the same matrix in motion:

![Animation: a grid with a small house on it turns and grows as the matrix is applied, then returns](matrix_in_motion.svg)

### Order matters

**Try this.** Stand up. Turn left, then walk three steps. Go back. Walk three steps, then turn left. You end up in different places. Matrices behave the same way: $AB$ is usually not $BA$.

![Turning left then walking ends in a different place from walking then turning left](order_matters.svg)

### Some moves cannot be undone

Turning the paper can be undone by turning it back. Squashing it flat onto a line cannot: many points land on the same spot, and you can no longer tell them apart.

![A grid collapses onto one line, and two different points land on the same spot](squashed_flat.svg)

Robots meet this in real life. Hold your arm out perfectly straight. Now try to move your hand farther away without leaning or pushing your shoulder forward. You can't. In that pose, one direction has been squashed flat. It is called a [[Singularities|singularity]].

**Check yourself**

1. A robot moves $(2, 5)$ and then $(-2, 1)$. Where is it?
2. A matrix sends *right* to $(0, 1)$ and *up* to $(-1, 0)$. What does it do to the paper, and where does $(3, 2)$ go?
3. A matrix sends *right* to $(1, 2)$ and *up* to $(2, 4)$. Can it be undone?

> [!success]- Answers
> 1. At $(0, 6)$.
> 2. It turns the paper a quarter turn to the left. $(3, 2)$ goes to $3(0, 1) + 2(-1, 0) = (-2, 3)$.
> 3. No. Both arrows land on the same line, so the whole sheet is squashed onto it.

**Stop here** if you wanted the picture. **Go on** if you want to calculate with it.

---

## Intermediate: use it

### The working tools

| Tool | Formula | A robot uses it for |
|---|---|---|
| Dot product | $\mathbf{a} \cdot \mathbf{b} = \sum_i a_i b_i = \lVert\mathbf{a}\rVert \lVert\mathbf{b}\rVert \cos\theta$ | How much of a force points along a motion |
| Cross product | $\mathbf{r} \times \mathbf{F}$ | [[Torque]] from a force at a distance |
| Length (norm) | $\lVert \mathbf{v} \rVert = \sqrt{\mathbf{v} \cdot \mathbf{v}}$ | Distance, speed, size of an error |
| Matrix times vector | $(A\mathbf{x})_i = \sum_j A_{ij} x_j$ | Applying a rotation, a [[Jacobian_Matrix\|Jacobian]] or a camera model |
| Transpose | $(A^T)_{ij} = A_{ji}$ | Undoing a rotation, since $R^{-1} = R^T$ |

### Changing frames

A camera reports a cup at $(0.3, 0.1)$ m in its own frame. The camera sits at $(0.5, 0.2)$ m from the robot's base, turned 90° to the left. Where is the cup for the robot?

![The robot base, a camera turned 90 degrees, and a cup that each describes with different numbers](camera_to_base.svg)

Rotate first, then shift:

$$
\mathbf{p}_{\text{base}} = R\,\mathbf{p}_{\text{cam}} + \mathbf{t}
= \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix} \begin{bmatrix} 0.3 \\ 0.1 \end{bmatrix} + \begin{bmatrix} 0.5 \\ 0.2 \end{bmatrix}
= \begin{bmatrix} 0.4 \\ 0.5 \end{bmatrix}
$$

A [[Homogeneous_Transformation]] packs $R$ and $\mathbf{t}$ into one matrix, so chains of frames become a product:

$$
T_{\text{base,cup}} = T_{\text{base,cam}}\; T_{\text{cam,cup}}
$$

**A habit that prevents bugs:** write both frames on every transform. Neighbouring labels must match, and they cancel.

### Solving for what you want

Most robot questions run backwards: *I know the result I want. What input gives it?* That is $A\mathbf{x} = \mathbf{b}$, with $\mathbf{x}$ unknown.

Take the two-link arm from [[Torque_and_Force_Calculations|Torque and Force Calculations]], with links of 0.4 m and 0.3 m. The upper arm is level and the forearm points straight up. The [[Jacobian_Matrix|Jacobian]] $J$ turns joint speeds into hand velocity:

$$
\begin{bmatrix} v_x \\ v_y \end{bmatrix} = \begin{bmatrix} -0.3 & -0.3 \\ 0.4 & 0 \end{bmatrix} \begin{bmatrix} \dot q_1 \\ \dot q_2 \end{bmatrix}
$$

We want the hand to rise straight up at 0.2 m/s, so $v_x = 0$ and $v_y = 0.2$.

- Second row: $0.4\,\dot q_1 = 0.2$, so $\dot q_1 = 0.5$ rad/s.
- First row: $-0.3(\dot q_1 + \dot q_2) = 0$, so $\dot q_2 = -0.5$ rad/s.

The shoulder lifts and the elbow turns back by the same amount, which keeps the forearm vertical.

### When there is no exact answer

| Shape of $A$ | Meaning | What to compute |
|---|---|---|
| Square, invertible | One answer | Solve directly |
| Tall: more equations than unknowns | Noisy measurements that disagree | Least squares: the smallest total squared error |
| Wide: fewer equations than unknowns | Many answers, as with a 7-joint arm | The smallest $\mathbf{x}$ that works |
| Singular | A direction is lost | See the advanced section |

The **determinant** tests a square matrix. It is the factor by which areas grow, so zero means "squashed flat". For the arm above, $\det J = 0.12$. For any pose of this arm, $\det J = 0.4 \times 0.3 \times \sin q_2$, which is zero exactly when the arm is straight or folded back on itself.

**Check yourself**

1. With the same arm in the same pose, what joint speeds move the hand straight back at 0.3 m/s ($v_x = -0.3$, $v_y = 0$)?
2. A rotation matrix $R$ takes camera directions to base directions. What takes them back?
3. You need $\mathbf{x}$ in $A\mathbf{x} = \mathbf{b}$. Why do programmers call `solve(A, b)` rather than compute $A^{-1}$?

> [!success]- Answers
> 1. Second row: $\dot q_1 = 0$. First row: $\dot q_2 = 1$ rad/s. Only the elbow moves.
> 2. $R^T$. For a rotation, the transpose is the inverse, so nothing needs to be solved.
> 3. It takes less work and usually loses less accuracy to rounding.

**Stop here** if you can now move between frames and solve small systems. **Go on** if you want to know what happens when solving fails.

---

## Advanced: derive it

### Every matrix is a turn, a stretch and a turn

Which directions does $A$ stretch most? Maximise $\lVert A\mathbf{v} \rVert^2 = \mathbf{v}^T A^T A\,\mathbf{v}$ over unit vectors $\mathbf{v}$. With a Lagrange multiplier $\lambda$ for $\mathbf{v}^T\mathbf{v} = 1$, setting the gradient to zero gives

$$
A^T A\,\mathbf{v} = \lambda \mathbf{v}
$$

So the special directions are eigenvectors of $A^T A$. That matrix is symmetric, so its eigenvectors $\mathbf{v}_i$ can be chosen orthonormal, and $\lambda_i = \lVert A\mathbf{v}_i \rVert^2 \ge 0$. Define the **singular values** $\sigma_i = \sqrt{\lambda_i}$ and, where $\sigma_i > 0$, set $\mathbf{u}_i = A\mathbf{v}_i / \sigma_i$. The $\mathbf{u}_i$ are orthonormal too:

$$
\mathbf{u}_i^T \mathbf{u}_j = \frac{\mathbf{v}_i^T A^T A\,\mathbf{v}_j}{\sigma_i \sigma_j} = \frac{\lambda_j\,\mathbf{v}_i^T \mathbf{v}_j}{\sigma_i \sigma_j} = \begin{cases} 1 & i = j \\ 0 & i \ne j \end{cases}
$$

Collect the columns, filling out $U$ with extra orthonormal vectors if needed, and you have the **singular value decomposition** (SVD):

$$
A = U \Sigma V^T
$$

Turn ($V^T$), stretch along the axes ($\Sigma$), turn again ($U$); either turn may include a reflection. Every real matrix has this form.

![A circle with two marked directions is turned, stretched into an ellipse, and turned again](turn_stretch_turn.svg)

### What it tells you about a robot

For $\mathbf{v} = J\dot{\mathbf{q}}$:

- **Lost directions.** If $\sigma_i = 0$, no joint speed moves the hand along $\mathbf{u}_i$.
- **Free motion.** Joint speeds in the null space of $J$ move the arm but not the hand. A 7-joint arm has at least one such direction, which it can use to swing its elbow around an obstacle.
- **Cost.** Moving along $\mathbf{u}_i$ at speed $s$ takes joint speeds of size $s / \sigma_i$. As $\sigma_i \to 0$, that blows up.

### Taming the blow-up

The pseudoinverse $J^+ = V\Sigma^+U^T$ divides by each non-zero $\sigma_i$. Near a singularity it asks for huge joint speeds. **Damped least squares** adds a price for joint speed:

$$
\min_{\dot{\mathbf{q}}}\; \lVert J\dot{\mathbf{q}} - \mathbf{v} \rVert^2 + \mu^2 \lVert \dot{\mathbf{q}} \rVert^2
$$

Setting the gradient to zero gives $(J^TJ + \mu^2 I)\,\dot{\mathbf{q}} = J^T\mathbf{v}$. In the SVD this replaces each factor $1/\sigma_i$ by

$$
\frac{\sigma_i}{\sigma_i^2 + \mu^2}
$$

For $\sigma_i \gg \mu$ this is almost $1/\sigma_i$. For $\sigma_i \to 0$ it goes to zero, and it never exceeds $1/(2\mu)$. The price is accuracy: near the singularity the hand moves more slowly than you asked.

![Joint speed per unit of hand speed against singular value: the exact answer has no limit, the damped one peaks at 10](damping_near_singularity.svg)

### Verify it

Install with `pip install numpy`.

```python
import numpy as np

def jacobian(q1, q2, L1=0.4, L2=0.3):
    s1, c1, s12, c12 = np.sin(q1), np.cos(q1), np.sin(q1 + q2), np.cos(q1 + q2)
    return np.array([[-L1*s1 - L2*s12, -L2*s12], [L1*c1 + L2*c12, L2*c12]])

def damped(J, v, mu):
    return np.linalg.solve(J.T @ J + mu**2 * np.eye(J.shape[1]), J.T @ v)

# The worked example: forearm up, hand rising at 0.2 m/s
J = jacobian(0, np.pi/2)
print("joint speeds    ", np.linalg.solve(J, [0, 0.2]).round(2))

# The SVD rebuilds J, and the determinant is the product of the singular values
U, S, Vt = np.linalg.svd(J)
print("U S Vt == J     ", np.allclose(U @ np.diag(S) @ Vt, J), " product of S:", S.prod().round(3))

# Elbow bent by only 2 degrees: ask the hand to reach outward at 0.1 m/s
J = jacobian(0, np.radians(2)); v = np.array([0.1, 0])
print("singular values ", np.linalg.svd(J)[1].round(4))
exact, safe = np.linalg.pinv(J) @ v, damped(J, v, mu=0.05)
print("exact speeds    ", exact.round(1), "rad/s")
print("damped speeds   ", safe.round(2), "rad/s, hand moves at", (J @ safe).round(4))

# Aligning two point clouds: the best rotation also comes from an SVD (Kabsch)
rng = np.random.default_rng(0); P = rng.normal(size=(50, 3))
R_true, _ = np.linalg.qr(rng.normal(size=(3, 3))); R_true *= np.sign(np.linalg.det(R_true))
Q = P @ R_true.T + [0.5, -0.2, 1.0]
U, _, Vt = np.linalg.svd((P - P.mean(0)).T @ (Q - Q.mean(0)))
D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])      # keeps a rotation from becoming a reflection
print("rotation found  ", np.allclose(Vt.T @ D @ U.T, R_true))
```

Expected output:

```
joint speeds     [ 0.5 -0.5]
U S Vt == J      True  product of S: 0.12
singular values  [0.7615 0.0055]
exact speeds     [  7.2 -16.7] rad/s
damped speeds    [ 0.08 -0.2 ] rad/s, hand moves at [ 0.0012 -0.0018]
rotation found   True
```

Read the middle three lines closely. The exact answer asks the elbow for almost 17 rad/s to creep outward at 0.1 m/s. Damping cuts that to 0.2 rad/s, but the hand now barely moves outward at all, and it drifts slightly sideways. Damping does not remove the singularity. It chooses a safe failure over a violent one.

### Which decomposition when

| Decomposition | Needs | Use it for |
|---|---|---|
| LU | Square, invertible | One-off solves |
| Cholesky, $A = LL^T$ | Symmetric positive definite | Mass matrices, covariances, [[Kalman_Filter\|Kalman filters]]; about half the work of LU |
| QR, $A = QR$ | Any | Least squares, more accurately than forming $A^TA$ |
| Eigen, $A = Q\Lambda Q^T$ | Symmetric | Principal axes of inertia or uncertainty |
| SVD | Any | Rank, singularities, pseudoinverse, alignment |

### Where it breaks

- **Mixed units.** A full Jacobian has rows in metres and rows in radians. Its singular values then change when you switch from metres to millimetres, so compare them only after choosing a length scale.
- **Rounding.** The condition number $\kappa = \sigma_{\max}/\sigma_{\min}$ says how much errors can grow. Double precision carries about 16 digits, and you can lose about $\log_{10}\kappa$ of them. Forming $A^TA$ squares $\kappa$.
- **Drifting rotations.** Multiplying many rotation matrices slowly spoils $R^TR = I$. Re-orthogonalise from time to time, or use [[Quaternions]].
- **Rotations are not a vector space.** Adding two rotation matrices does not give a rotation. That is where [[Lie_Groups]] begin.

**Check yourself**

1. Show that damped least squares never asks for more than $\lVert\mathbf{v}\rVert / (2\mu)$ of joint speed.
2. The hand of a straight arm cannot move outward. What does the same SVD say about pushing outward?
3. In the code, set `mu=0.005`. What do you gain and what do you risk?

> [!success]- Answers
> 1. The factor $\sigma/(\sigma^2 + \mu^2)$ is largest where its derivative is zero, at $\sigma = \mu$, where it equals $1/(2\mu)$. $U$ and $V$ do not change lengths, so the bound carries over to $\lVert\dot{\mathbf{q}}\rVert$.
> 2. Torques are $J^T\mathbf{F} = V\Sigma^T U^T\mathbf{F}$. Along the lost direction $\sigma = 0$, so the push needs no joint torque. What you cannot move, you can brace against for free.
> 3. The hand reaches about 0.055 m/s, over half of what you asked. The joints now need up to 9 rad/s, which may exceed what your motors can do. Real controllers often raise $\mu$ only as the arm nears a singularity.

---

## Where to go next

- **Backward:** [[Torque_and_Force_Calculations|Torque and Force Calculations]] uses the same arm.
- **Sideways:** [[Calculus_for_Robotics]], [[Probability_and_Statistics_for_Robotics]]
- **Forward:** [[Rotation_Matrix]], [[Homogeneous_Transformation]], [[Jacobian_Matrix]], [[Singularities]]

**Books:** Gilbert Strang, *Introduction to Linear Algebra*. Sheldon Axler, *Linear Algebra Done Right*. Kevin Lynch and Frank Park, *Modern Robotics*, chapter 3. Gene Golub and Charles Van Loan, *Matrix Computations*.
