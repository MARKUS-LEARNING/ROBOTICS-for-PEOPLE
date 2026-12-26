---
title: Rotation Matrix
description: "How a robot describes which way something points, taught at three depths: sine and cosine as shadows of a turning arrow, the matrix whose columns are the turned axes, and the exponential that turns angular velocity into orientation."
tags:
  - mathematics
  - spatial-math
  - rotation
  - so3
  - linear-algebra
  - kinematics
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
  - "[[Homogeneous_Transformation]]"
  - "[[Euler_Angles]]"
  - "[[Quaternions]]"
  - "[[Lie_Groups]]"
key_takeaways:
  - "The columns of a rotation matrix are the turned axes."
  - "To undo a rotation, transpose it."
  - "In three dimensions, order matters: tip then turn is not turn then tip."
  - "Never add small changes to a rotation. Multiply by small rotations."
sources:
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
  - "Ragep, F. J. (2014). From Tun to Turun: The Twists and Turns of the Tusi-Couple. https://www.mpiwg-berlin.mpg.de/preprint/tun-turun-twists-and-turns-tusi-couple"
---

# Rotation Matrix

**The question:** how does a robot write down which way something points?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | See sine and cosine as shadows, and why the order of turns matters | Angles in degrees |
| [Intermediate](#intermediate-use-it) | Build a rotation matrix by looking, chain rotations and undo them | [[Linear_Algebra_for_Robotics\|Linear Algebra]], beginner section |
| [Advanced](#advanced-derive-it) | Derive the rules from "lengths don't change", and integrate a gyroscope safely | [[Calculus_for_Robotics\|Calculus]], matrices |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Rotation* is from Latin *rota*, "wheel". Many of our words for direction are Arabic, from one word: *samt* (سمت), "way, direction". Its plural *as-sumūt* became *azimuth*, the compass angle. *Samt ar-ra's*, "the way over the head", was misread by medieval copyists and became *zenith*. And *naẓīr as-samt*, "opposite the zenith", left us *nadir*.

---

## Beginner: feel it

### What a turn keeps

**Try this.** Lay a pencil on the table and hold down one end with a finger. Swing the other end round. The tip moves, but it stays the same distance from your finger the whole way. That is what makes it a rotation: **distances never change**.

### Sine and cosine are shadows

Take an arrow of length 1 and turn it. Shine a light from above, and its shadow on the floor says how far *right* the tip is. Shine a light from the side, and its shadow on the wall says how far *up* it is.

![Animation: a turning arrow and its two shadows, one on the horizontal axis and one on the vertical](turning_arrow.svg)

The floor shadow is called the **cosine** of the angle and the wall shadow the **sine**. That is all they are: "how far right" and "how far up" for an arrow of length 1.

| Angle | Right (cosine) | Up (sine) |
|---|---|---|
| 0° | 1 | 0 |
| 30° | 0.87 | 0.50 |
| 90° | 0 | 1 |
| 180° | −1 | 0 |

### Order matters

**Try this.** Stand a book up, cover facing you. Tip it onto its side, top to the left. Then turn it a quarter turn to its left, as if on a turntable. Remember how it ends. Start again, and do the two turns in the other order.

![A book tipped then turned, and turned then tipped, ends in two different poses](book_turned_two_ways.svg)

On a flat table, the order of turns makes no difference. In three dimensions it does. This is one of the commonest causes of robot bugs.

**Check yourself**

1. An arrow points right, at $(1, 0)$. You turn it a quarter turn to the left, twice. Where does it point?
2. An arrow of length 1 is turned to 60°. Use the table to work out its two shadows. (Hint: 60° from the floor is 30° from the wall.)
3. A mirror also keeps every distance the same. Why is it not a rotation?

> [!success]- Answers
> 1. At $(-1, 0)$, to the left.
> 2. The two shadows of 30° swap: right 0.50, up 0.87.
> 3. It swaps left and right. However you turn your right hand, it never becomes a left hand.

**Stop here** if you wanted the picture. **Go on** if you want to calculate.

---

## Intermediate: use it

### Read the matrix off the picture

A matrix is fixed by where the arrows land ([[Linear_Algebra_for_Robotics|Linear Algebra]]). So turn both axes by $\theta$ and write down where they go:

![After a 30 degree turn, right lands at (0.87, 0.50) and up lands at (-0.50, 0.87)](where_the_axes_land.svg)

$$
R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}, \qquad
R(30°) = \begin{bmatrix} 0.87 & -0.50 \\ 0.50 & 0.87 \end{bmatrix}
$$

**The columns of a rotation matrix are the turned axes.** You can build one by looking, without any trigonometry, whenever you can see where the new axes point.

**Example.** Turn the point $(2, 1)$ by 30°: $(2 \times 0.87 - 0.50,\; 2 \times 0.50 + 0.87) = (1.23, 1.87)$. Its distance from the centre is $\sqrt{5}$ before and after.

### Two meanings, one matrix

A rotation matrix can move the object, or change the viewpoint. The numbers are the same:

![Left: the cup is carried 30 degrees left around the robot. Right: the robot turns 30 degrees right. Both leave the cup 30 degrees to the left](object_or_viewer.svg)

To keep track, write the frames as labels. $R_{ab}$ gives the axes of frame $b$ as seen from frame $a$, and turns $b$-coordinates into $a$-coordinates:

$$
\mathbf{v}_a = R_{ab}\,\mathbf{v}_b, \qquad R_{ac} = R_{ab}\,R_{bc}, \qquad R_{ba} = R_{ab}^{-1} = R_{ab}^T
$$

Matching labels in the middle cancel. If they don't match, the formula is wrong.

### In three dimensions

Turning about one axis leaves that axis alone and turns the other two:

$$
R_x = \begin{bmatrix} 1 & 0 & 0 \\ 0 & c & -s \\ 0 & s & c \end{bmatrix}, \quad
R_y = \begin{bmatrix} c & 0 & s \\ 0 & 1 & 0 \\ -s & 0 & c \end{bmatrix}, \quad
R_z = \begin{bmatrix} c & -s & 0 \\ s & c & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

Here $c = \cos\theta$ and $s = \sin\theta$. Now check the book, with $x$ toward you, $y$ to your right and $z$ up. Its top points along $(0, 0, 1)$:

- Tip, then turn: $R_z(90°)R_x(90°)$ sends it to $(1, 0, 0)$. The top points at you.
- Turn, then tip: $R_x(90°)R_z(90°)$ sends it to $(0, -1, 0)$. The top points left.

The first turn applied is the one nearest the vector. Multiplying on the **left** turns about the fixed world axes. Multiplying on the **right** turns about the object's own, already turned axes.

### Two turns that make a straight line

In the 13th century the astronomer Naṣīr al-Dīn al-Ṭūsī combined two circular motions so that a point slides along a straight line. Our two-link arm can do it. Make the links equal, and turn the elbow back twice as fast as the shoulder turns forward:

![Animation: an arm with equal links slides its hand along a straight line](two_turns_one_line.svg)

The hand is at $L(\cos\theta, \sin\theta) + L(\cos(-\theta), \sin(-\theta)) = (2L\cos\theta,\ 0)$. The "up" parts cancel. Copernicus later used the same device.

### Which description to use

| Description | Numbers | Good for | Watch out for |
|---|---|---|---|
| Rotation matrix | 9 | Rotating many points, chaining frames | Drifts when updated carelessly |
| [[Euler_Angles]] | 3 | Talking to people | Many conventions; gimbal lock |
| [[Quaternions]] | 4 | Storing, blending, updating | $q$ and $-q$ mean the same rotation |
| Axis and angle | 3 or 4 | Describing one turn, small errors | No simple rule for chaining |

**Check yourself**

1. A camera is turned 30° to the left of the robot. It sees something directly to its own left, along $(0, 1)$. Which direction is that for the robot?
2. You know $R_{ab}$ and $R_{cb}$. How do you get $R_{ac}$?
3. Is $\begin{bmatrix} 0 & 1 \\ 1 & 0 \end{bmatrix}$ a rotation?

> [!success]- Answers
> 1. The second column of $R(30°)$: $(-0.50, 0.87)$.
> 2. $R_{ac} = R_{ab}R_{bc} = R_{ab}R_{cb}^T$.
> 3. No. It swaps the two axes, which is a mirror. Its determinant is −1. A rotation has +1.

**Stop here** if you can now build, chain and undo rotations. **Go on** if you want to know how a robot keeps track of its orientation over time.

---

## Advanced: derive it

### From "lengths don't change" to the definition

Require $\lVert R\mathbf{v}\rVert = \lVert\mathbf{v}\rVert$ for every $\mathbf{v}$. Then $\mathbf{v}^T(R^TR - I)\mathbf{v} = 0$ for every $\mathbf{v}$, and since $R^TR - I$ is symmetric, it must be zero:

$$
R^TR = I
$$

Taking determinants gives $\det R = \pm 1$. Rotations can be reached from standing still without a jump, and the determinant cannot jump from $+1$ to $-1$ on the way, so $\det R = +1$. These matrices form the group $SO(3)$, the **special orthogonal group**. $R^TR = I$ is six independent conditions on nine numbers, which leaves the three degrees of freedom you can feel in your wrist.

### Angular velocity

Differentiate $RR^T = I$:

$$
\dot R R^T + R\dot R^T = 0 \quad\Longrightarrow\quad \dot R R^T = -(\dot R R^T)^T
$$

So $\dot R R^T$ is skew-symmetric. A skew-symmetric $3 \times 3$ matrix has only three free numbers, and we name them $\boldsymbol\omega$:

$$
\dot R = [\boldsymbol\omega]_\times R, \qquad
[\boldsymbol\omega]_\times = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix}, \qquad [\boldsymbol\omega]_\times\mathbf{v} = \boldsymbol\omega \times \mathbf{v}
$$

That is angular velocity in *world* axes. A gyroscope rides on the robot and measures in *body* axes, and then $\dot R = R\,[\boldsymbol\omega_b]_\times$. Mixing up the two sides is a classic source of attitude bugs.

### Rodrigues' formula

For a constant unit axis $\hat{\boldsymbol\omega}$ and angle $\theta$, the solution is a matrix exponential, $R = e^{[\hat{\boldsymbol\omega}]_\times\theta}$. Write $K = [\hat{\boldsymbol\omega}]_\times$. For a unit axis $K^3 = -K$, so every higher power in the series folds back onto $K$ or $K^2$, and the terms gather into sine and cosine:

$$
R = I + \sin\theta\,K + (1 - \cos\theta)\,K^2
$$

![A vector turning about a slanted axis traces a cone. The part along the axis stays, the part across it goes round](turning_about_an_axis.svg)

You can see the formula in the picture. The part of $\mathbf{v}$ along the axis stays. The part across it goes round a circle, by $\cos\theta$ and $\sin\theta$. To go back, the angle comes from the trace, $\operatorname{tr} R = 1 + 2\cos\theta$, and the axis from $R - R^T = 2\sin\theta\,K$.

### Updating without drifting

A gyroscope gives $\boldsymbol\omega_b$ a thousand times a second. The tempting update $R \leftarrow R + R[\boldsymbol\omega_b]_\times h$ leaves the group at once. Each step lengthens the part across the axis by $\sqrt{1 + \omega^2h^2}$, exactly as explicit Euler pumped energy into the spring in [[Calculus_for_Robotics|Calculus]]:

![Adding small changes makes the tip spiral outward to 1.39 times its length after one turn. Multiplying by rotations keeps it on the circle](spiral_from_small_steps.svg)

Multiply by a small rotation instead: $R \leftarrow R\,e^{[\boldsymbol\omega_b]_\times h}$. If rounding still builds up, project back to the nearest rotation. With $R = U\Sigma V^T$, that is

$$
R_{\text{fixed}} = U\,\operatorname{diag}(1, 1, \det(UV^T))\,V^T
$$

The determinant term keeps a badly damaged matrix from coming back as a mirror image.

### Verify it

Install with `pip install numpy`.

```python
import numpy as np

def skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
def rot(axis, angle):
    K = skew(np.asarray(axis, float) / np.linalg.norm(axis))
    return np.eye(3) + np.sin(angle)*K + (1 - np.cos(angle))*K @ K

X, Z, q = [1, 0, 0], [0, 0, 1], np.pi/2
print("tip then turn      ", (rot(Z, q) @ rot(X, q) @ [0, 0, 1]).round(2) + 0)
print("turn then tip      ", (rot(X, q) @ rot(Z, q) @ [0, 0, 1]).round(2) + 0)

# Rodrigues against the exponential series, and against the definition of a rotation
rng = np.random.default_rng(0); ok = []
for _ in range(500):
    a, t = rng.normal(size=3), rng.uniform(0, np.pi); R = rot(a, t); K = skew(a / np.linalg.norm(a)) * t
    S = term = np.eye(3)
    for n in range(1, 40):
        term = term @ K / n; S = S + term
    ok.append(np.allclose(R, S) and np.allclose(R.T @ R, np.eye(3)) and np.isclose(np.arccos((np.trace(R) - 1)/2), t))
print("Rodrigues agrees   ", all(ok))

# One full turn in 60 steps: add changes, or multiply rotations?
h = 2*np.pi/60; add = mult = np.eye(3)
for _ in range(60):
    add = add + add @ skew([0, 0, 1]) * h
    mult = mult @ rot(Z, h)
print("length after 1 turn", np.linalg.norm(add[:, 0]).round(2), "adding,", np.linalg.norm(mult[:, 0]).round(2), "multiplying")
U, _, Vt = np.linalg.svd(add); fixed = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
print("repaired by SVD    ", np.allclose(fixed.T @ fixed, np.eye(3)), " angle still off by", np.degrees(np.arccos((np.trace(fixed) - 1)/2)).round(1), "degrees")
```

Expected output:

```
tip then turn       [1. 0. 0.]
turn then tip       [ 0. -1.  0.]
Rodrigues agrees    True
length after 1 turn 1.39 adding, 1.0 multiplying
repaired by SVD     True  angle still off by 1.3 degrees
```

The last line is a warning. Repairing the matrix makes it a rotation again, but not the *right* rotation. The step error is still in there.

### Where it breaks

- **Half turns.** At $\theta = 180°$, $\sin\theta = 0$ and $R - R^T$ says nothing about the axis. Library routines treat that case separately.
- **Hidden conventions.** Does $R$ map body to world, or world to body? Both are in use. Test with one 90° turn you can check by hand before trusting a new library.
- **Averaging.** The average of two rotation matrices is not a rotation. Blend with [[Quaternions]] or on the [[Lie_Groups|Lie group]].

**Check yourself**

1. Two estimates of a robot's orientation are $R_1$ and $R_2$. How far apart are they, as one angle?
2. Why does the trace not care which axis you turned about?
3. Show that one step of the naive update stretches a vector across the axis by $\sqrt{1 + \omega^2h^2}$.

> [!success]- Answers
> 1. The turn from one to the other is $R_1^TR_2$, so $\theta = \arccos\big((\operatorname{tr}(R_1^TR_2) - 1)/2\big)$.
> 2. Changing the axis means viewing the same turn from another frame, $QRQ^T$, and $\operatorname{tr}(QRQ^T) = \operatorname{tr}(R)$.
> 3. The added change $h\,\boldsymbol\omega \times \mathbf{v}$ is perpendicular to $\mathbf{v}$ and has length $\omega h\lVert\mathbf{v}\rVert$. Pythagoras does the rest.

---

## Where to go next

- **Backward:** [[Linear_Algebra_for_Robotics|Linear Algebra]]
- **Sideways:** [[Quaternions]], [[Euler_Angles]]
- **Forward:** [[Homogeneous_Transformation]] adds position, then [[Forward_Kinematics]], [[Lie_Groups]], [[IMU_Sensors]]
