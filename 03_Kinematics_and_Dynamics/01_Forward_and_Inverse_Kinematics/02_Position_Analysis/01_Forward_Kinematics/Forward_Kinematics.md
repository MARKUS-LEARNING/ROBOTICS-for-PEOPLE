---
title: Forward Kinematics (FK)
description: "Joint angles in, hand position out. Taught at three depths: walking along an arm, chaining one transform per joint, and the product of exponentials with a calibration that finds a robot's hidden errors."
tags:
  - kinematics
  - forward-kinematics
  - manipulator-arm
  - mobile-robot
  - dh-parameters
  - product-of-exponentials
type: method
level: beginner
depths:
  - beginner
  - intermediate
  - advanced
subfield:
  - kinematics-dynamics
status: draft
author: Jordan_Smith
date: 2025-04-28
prerequisites:
  - "[[Degrees_of_Freedom]]"
related:
  - "[[Kinematics]]"
  - "[[Inverse_Kinematics]]"
  - "[[Homogeneous_Transformation]]"
  - "[[DH_Parameters]]"
  - "[[Product_of_Exponentials]]"
  - "[[Jacobian_Matrix]]"
  - "[[Cartesian_Space]]"
  - "[[Configuration_Space]]"
  - "[[Lie_Groups]]"
key_takeaways:
  - "Joint angles in, hand pose out. For a chain of joints there is always exactly one answer."
  - "A joint angle is measured from the link before it, so angles add up along the arm."
  - "One transform per joint, multiplied in order from base to hand."
  - "The answer is only as good as the zeros and lengths you put in. Calibrate them."
sources:
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
  - "Denavit, J. and Hartenberg, R. S. (1955). A Kinematic Notation for Lower-Pair Mechanisms Based on Matrices. https://doi.org/10.1115/1.4011045"
  - "Horn, B. K. P. (1987). New Notation for Serial Kinematic Chains. https://ocw.mit.edu/courses/6-801-machine-vision-fall-2004/08967a8a9fe8af8d04da044023796f3f_notation.pdf"
---

# Forward Kinematics (FK)

**The question:** a robot can feel its joint angles. How does it know where its hand is?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | Find the hand by walking along the arm | Angles in degrees |
| [Intermediate](#intermediate-use-it) | Compute the hand pose of any chain of joints | [[Homogeneous_Transformation]], intermediate section |
| [Advanced](#advanced-derive-it) | Describe an arm by its axes alone, and calibrate one from measurements | [[Homogeneous_Transformation]], advanced section |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Kinematics* is from Greek *kinēma*, "movement", the same word that gave us *cinema*. It studies motion without asking what force causes it. The Arabic for movement is *ḥaraka* (حركة), and it is also the name of the small vowel marks in Arabic writing. The letters stand still, and the marks set them moving. An arm is similar: the links are fixed, and the joint angles bring them to life. *Forward* means from cause to effect: from the angles to the hand.

---

## Beginner: feel it

### Walk along the arm

**Try this.** Close your eyes, stretch out an arm, bend the elbow and hold still. Point to that hand with the other one. You found it without looking, because your body senses the angles of your joints and knows how long your bones are.

A robot does the same. Its arm has an upper part 0.4 m long and a forearm 0.3 m long, and a sensor in each joint. To find the hand, pretend to walk along the arm:

![Face 30 degrees and walk 0.4 m to the elbow, then turn 45 degrees more and walk 0.3 m to the hand at (0.42, 0.49)](walk_along_the_arm.svg)

Turn, walk, turn, walk. That is **forward kinematics**: joint angles in, hand position out.

Quarter turns need no calculator. Start at the shoulder, facing right:

| Shoulder | Elbow | The walk | Hand |
|---|---|---|---|
| 0° | 0° | right 0.4, right 0.3 | (0.7, 0) |
| 0° | 90° | right 0.4, up 0.3 | (0.4, 0.3) |
| 90° | 0° | up 0.4, up 0.3 | (0, 0.7) |
| 90° | −90° | up 0.4, right 0.3 | (0.3, 0.4) |

### One answer, every time

![Animation: the shoulder and elbow swing, and the hand traces a closed loop](two_angles_one_hand.svg)

Set the same angles, and the hand comes to the same place. There is never a choice and never a "no answer". The opposite question, *which angles put my hand on the cup?*, is harder. It can have two answers, or none. That is [[Inverse_Kinematics|inverse kinematics]].

### Where can the hand go?

![The reachable area is a ring: 0.7 m on the outside, with a hole of radius 0.1 m](reachable_ring.svg)

With the arm straight, the hand is 0.7 m away. With the arm folded back, it is 0.1 m away. If the joints can turn all the way round, everything in between can be reached. This is the arm's **workspace**.

**Check yourself**

1. Both joints are at 90°. Where is the hand?
2. With the arm straight, you turn one joint by a tiny amount. Which joint moves the hand more, the shoulder or the elbow?
3. A cup stands 0.75 m from the shoulder. What are your options?

> [!success]- Answers
> 1. Up 0.4, then turn left and walk 0.3: $(-0.3, 0.4)$.
> 2. The shoulder. It swings all 0.7 m of arm. The elbow swings only 0.3 m.
> 3. Move the base closer, or use a longer arm or tool. No choice of angles will do it.

**Stop here** if you wanted the picture. **Go on** if you want to calculate.

---

## Intermediate: use it

### Angles add up

The elbow sensor does not know where the floor is. It measures from the upper arm:

![The elbow sensor reads 45 degrees, but from the floor the forearm stands at 75 degrees](angles_add_up.svg)

So the forearm's direction is $q_1 + q_2$, and the two walks give

$$
x = L_1\cos q_1 + L_2\cos(q_1 + q_2), \qquad y = L_1\sin q_1 + L_2\sin(q_1 + q_2)
$$

**Example.** For $q = (30°, 45°)$: $x = 0.4 \times 0.866 + 0.3 \times 0.259 = 0.424$ m and $y = 0.4 \times 0.5 + 0.3 \times 0.966 = 0.490$ m. The hand *faces* 75°.

Writing $\cos q_2$ where $\cos(q_1 + q_2)$ belongs is the classic beginner's bug. It hides well, because it gives the right answer whenever $q_1 = 0$.

### One transform per joint

Adding angles works only in a flat world. The general rule is the one from [[Homogeneous_Transformation]]: give every link a frame, and multiply.

$$
T_{\text{base,hand}} = T_{01}(q_1)\;T_{12}(q_2)\cdots T_{n-1,n}(q_n)\;T_{n,\text{tool}}
$$

Each joint contributes two things:

$$
T_{i-1,i}(q_i) = \underbrace{T_{\text{fixed},i}}_{\text{how it was built}}\;\underbrace{\operatorname{Rot}(\text{axis}_i,\, q_i)}_{\text{how it has moved}}
$$

The fixed part never changes. A sliding joint has a shift along its axis in place of the turn. The last matrix, the tool, says where the fingertips are. Change the gripper, and only that one matrix changes.

This is just what a robot description file stores. In the Unified Robot Description Format (URDF), every joint has an `origin`, the fixed part, and an `axis`. See [[URDF]].

### An arm in three dimensions

Put the two-link arm on a turntable, with the shoulder 0.3 m above the floor:

![The arm on a turntable. At home the hand is at (0.7, 0, 0.3). With turntable and elbow at 90 degrees it is at (0, 0.4, 0.6)](arm_on_a_turntable.svg)

Check it by walking: up 0.3, along $y$ for 0.4, up 0.3 more. The hand is at $(0, 0.4, 0.6)$. This program walks along any chain:

```python
import numpy as np

def turn(axis, q):
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    T = np.eye(4); T[:3, :3] = np.eye(3) + np.sin(q)*K + (1 - np.cos(q))*K @ K
    return T
def shift(p):
    T = np.eye(4); T[:3, 3] = p
    return T

# Every joint: where it sits on the link before it, and the axis it turns about
JOINTS = [((0, 0, 0), (0, 0, 1)), ((0, 0, 0.3), (0, -1, 0)), ((0.4, 0, 0), (0, -1, 0))]
TOOL = shift((0.3, 0, 0))

def forward(q):
    T = np.eye(4)
    for (origin, axis), angle in zip(JOINTS, q):
        T = T @ shift(origin) @ turn(axis, angle)
    return T @ TOOL

for q in ([0, 0, 0], [90, 0, 90], [0, 30, 45]):
    print(q, (forward(np.radians(q))[:3, 3].round(3) + 0).tolist())
```

Expected output:

```
[0, 0, 0] [0.7, 0.0, 0.3]
[90, 0, 90] [0.0, 0.4, 0.6]
[0, 30, 45] [0.424, 0.0, 0.79]
```

The last line is the flat example again, lifted by the 0.3 m post. To describe another robot, change the list.

### What it is used for

```mermaid
flowchart LR
    E["joint sensors"] --> F["forward kinematics"]
    F --> A["show the robot on screen"]
    F --> B["steer the hand"]
    F --> C["check for collisions"]
    F --> D["place what the hand camera sees"]
```

It is cheap enough to run in every control cycle: one matrix product per joint, and the position of every link comes free along the way.

### Which error costs most?

The formula is exact. The numbers you feed it are not. With the arm at $(0°, 90°)$:

![Miss at the hand: 8.7 mm for one degree at the shoulder, 5.2 mm for one degree at the elbow, 1 mm for a link 1 mm too long, 0.8 mm for one count of a 12-bit encoder](which_error_costs_most.svg)

A joint whose zero is off by one degree does far more harm than a badly measured link. After replacing a motor or an encoder, set the zero again before you trust the hand position.

### Robots on wheels

A wheel angle does not tell you where a robot is, because that depends on the whole path. So for wheels, forward kinematics gives *velocity*. For two driven wheels of radius $r$, a distance $b$ apart:

$$
v = \frac{r(\dot\phi_R + \dot\phi_L)}{2}, \qquad \omega = \frac{r(\dot\phi_R - \dot\phi_L)}{b}
$$

The average drives and the difference turns. Adding up those small motions, along arcs, is **odometry**. See [[Homogeneous_Transformation]] for the arcs and [[Nonholonomic_Constraint]] for why the path matters.

**Check yourself**

1. The two-link arm is at $q = (0°, 90°)$ and you fit a gripper 0.1 m longer. Where are the fingertips now, and which matrix changed?
2. Another robot's forearm sensor measures from the *floor*. It reads 75° while the shoulder reads 30°. What is $q_2$?
3. A robot has wheels of radius 0.05 m set 0.4 m apart. The right one turns at 10 rad/s and the left one at 6 rad/s. How does it move?

> [!success]- Answers
> 1. The forearm points up, so they are at $(0.4, 0.4)$. Only the tool matrix changed.
> 2. $75° - 30° = 45°$. Mixing up the two kinds of sensor is a common bug when porting code between robots.
> 3. $v = 0.05 \times 16 / 2 = 0.4$ m/s and $\omega = 0.05 \times 4 / 0.4 = 0.5$ rad/s. It curves left on a circle of radius $v/\omega = 0.8$ m.

**Stop here** if you can now compute the hand pose of a robot. **Go on** if you want to describe an arm without frames, and to make a real one accurate.

---

## Advanced: derive it

### Turn the far joint first

Frames on every link are a bookkeeping device. The arm itself has only axes. Start from the **home** pose, where every joint reads zero and the hand pose is $M$. Now move the joints one at a time, starting with the one *farthest* from the base:

![Home, then the elbow turned by 60 degrees about its home axis, then the whole arm turned by 40 degrees about the shoulder](far_joint_first.svg)

When the elbow turns, nothing before it has moved, so its axis is still where it was at home. The same is true of every joint, all the way back to the shoulder. So all the axes can be written down once, in the base frame.

Turning about an axis with unit direction $\hat{\boldsymbol\omega}$ through a point $\mathbf{p}$ is a rigid motion with a constant twist. A body point at the origin moves with velocity $-\hat{\boldsymbol\omega} \times \mathbf{p}$, so the **screw axis** and its motion are

$$
\mathcal{S} = \begin{bmatrix} \hat{\boldsymbol\omega} \\ -\hat{\boldsymbol\omega} \times \mathbf{p} \end{bmatrix}, \qquad \text{motion} = e^{[\mathcal{S}]q}
$$

For a sliding joint along $\hat{\mathbf{v}}$, take $\mathcal{S} = (\mathbf{0}, \hat{\mathbf{v}})$. Each motion happens in the fixed base frame, so each new one multiplies on the left:

$$
T(\mathbf{q}) = e^{[\mathcal{S}_1]q_1}\,e^{[\mathcal{S}_2]q_2}\cdots e^{[\mathcal{S}_n]q_n}\,M
$$

This is the **Product of Exponentials (PoE)** formula, due to Brockett (1984). It needs two frames, base and hand, and nothing in between. See [[Product_of_Exponentials]].

### Four numbers per joint

Older books and many robot manuals use **Denavit-Hartenberg (DH) parameters**, published in 1955. A general pose needs six numbers. If you place each frame with its $z$ along the joint axis and its $x$ along the common perpendicular to the next axis, two of the six are always zero, and four remain:

$$
T_{i-1,i} = \operatorname{Rot}_z(\theta_i)\,\operatorname{Trans}_z(d_i)\,\operatorname{Trans}_x(a_i)\,\operatorname{Rot}_x(\alpha_i)
$$

That is as few as possible, but there is a price. Suppose two joint axes are meant to be parallel, 0.4 m apart, and the factory gets one of them very slightly wrong:

![Where two nearly parallel axes cross: 23 m away for a tilt of one degree, 229 m for a tenth of a degree](nearly_parallel_axes.svg)

The common perpendicular runs away to where the axes cross. For a tenth of a degree, $d$ jumps by 229 m and $a$ drops from 0.4 m to zero. The formula still works, but a tiny change in the robot has made a huge change in its parameters, and calibration breaks down. Screw axes change only a little when the robot changes a little.

| | DH parameters | Product of exponentials |
|---|---|---|
| Numbers per joint | 4 | 6, with constraints between them |
| Frames | One per link, by strict rules | Base and hand only |
| Nearly parallel axes | Parameters jump | No problem |
| Conventions to confuse | Two, "standard" and "modified" | World or body axes |
| Where you meet it | Data sheets, older code | Modern textbooks, calibration |

### Calibrate it

Collect the uncertain numbers, zero offsets and lengths, in a vector $\boldsymbol\phi$. Measure the hand at many poses. Each measurement compares the truth with the model, and for small errors

$$
\mathbf{y}_k - \mathbf{f}(\mathbf{q}_k, \boldsymbol\phi) \approx \frac{\partial \mathbf{f}}{\partial \boldsymbol\phi}\,\delta\boldsymbol\phi
$$

Stack all the poses, solve for $\delta\boldsymbol\phi$ by least squares, update and repeat. It is the same reaching by slopes as in [[Calculus_for_Robotics|Calculus]], but now it moves the *model* onto the robot. Here are 40 new poses that the fit has never seen:

![Miss at the hand in millimetres, before and after calibration. Before: a cloud up to about 10 mm from the centre. After: within half a millimetre](before_and_after_calibration.svg)

### Verify it

Install with `pip install numpy scipy`.

```python
import numpy as np
from scipy.linalg import expm

def skew(w): return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
def screw(w, p):
    S = np.zeros((4, 4)); S[:3, :3] = skew(w); S[:3, 3] = -np.cross(w, p)
    return S
def pose(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T
def turn(w, q): return pose(expm(skew(w) * q))

# The arm on a turntable: joint by joint, and by screw axes read off the home pose
Z, Y = (0, 0, 1), (0, -1, 0)
def frames(q): return turn(Z, q[0]) @ pose(t=(0, 0, .3)) @ turn(Y, q[1]) @ pose(t=(.4, 0, 0)) @ turn(Y, q[2]) @ pose(t=(.3, 0, 0))
S = [screw(Z, (0, 0, 0)), screw(Y, (0, 0, .3)), screw(Y, (.4, 0, .3))]; M = pose(t=(.7, 0, .3))
def poe(q): return expm(S[0]*q[0]) @ expm(S[1]*q[1]) @ expm(S[2]*q[2]) @ M
rng = np.random.default_rng(0)
print("PoE equals frames:", all(np.allclose(frames(q), poe(q)) for q in rng.uniform(-3, 3, (500, 3))))

# Calibrate the two-link arm: zero offsets and lengths, from 40 measured hand positions
def hand(Q, p):
    a, b = Q[:, 0] + p[0], Q[:, 0] + p[0] + Q[:, 1] + p[1]
    return np.column_stack([p[2]*np.cos(a) + p[3]*np.cos(b), p[2]*np.sin(a) + p[3]*np.sin(b)])
true = np.array([np.radians(1.0), np.radians(-0.6), 0.402, 0.299]); drawing = np.array([0, 0, 0.4, 0.3])
Q = rng.uniform(-2.2, 2.2, (80, 2)); Y80 = hand(Q, true) + rng.normal(0, 0.0002, (80, 2))
p = drawing.copy()
for _ in range(4):
    J = np.column_stack([(hand(Q[:40], p + d) - hand(Q[:40], p)).ravel() / 1e-6 for d in np.eye(4) * 1e-6])
    p = p + np.linalg.lstsq(J, (Y80[:40] - hand(Q[:40], p)).ravel(), rcond=None)[0]
miss = lambda p: 1000 * np.sqrt(np.mean(np.sum((Y80[40:] - hand(Q[40:], p))**2, axis=1)))
print("zero offsets found (deg):", np.degrees(p[:2]).round(2), "  lengths (mm):", (1000*p[2:]).round(1))
print(f"typical miss on 40 new poses: {miss(drawing):.1f} mm before, {miss(p):.1f} mm after")
```

Expected output:

```
PoE equals frames: True
zero offsets found (deg): [ 1.  -0.6]   lengths (mm): [402. 299.]
typical miss on 40 new poses: 8.1 mm before, 0.3 mm after
```

The miss that is left is the noise of the measurement itself. No model can do better.

### Where it breaks

- **Links that bend.** Forward kinematics says where a *rigid* arm would be. Under load, links flex and gears wind up, and an encoder on the motor side cannot see it. Measure stiffness, or put a sensor at the hand.
- **Faults that look alike.** A shoulder zero that is off by 1° and a tracker that is mounted 1° crooked give identical data. No amount of measuring separates them. Check the [[Linear_Algebra_for_Robotics|condition number]] of the stacked matrix before you believe a calibration.
- **Closed loops.** In a [[Parallel_Mechanisms_and_Robots|parallel robot]] several legs hold one platform. There the roles swap: the inverse is easy, one leg at a time, while the forward problem is a set of coupled equations with several solutions. See [[Stewart_Platform]].
- **No fixed base.** A walking or flying robot has no bolted-down frame to start from. The pose of its body must be *estimated* first, and any error in it is carried to every hand and foot.
- **Two DH conventions.** "Standard" and "modified" tables look the same and give different robots. Test one pose you can check by hand.

**Check yourself**

1. Write the screw axis of the elbow of the flat arm at home, with $z$ out of the page.
2. In the product of exponentials, joint 1 multiplies last, although it is the nearest to the base. Why must it?
3. You calibrate using poses that all have the elbow at 90°. Which parameters can you not separate?

> [!success]- Answers
> 1. $\hat{\boldsymbol\omega} = (0, 0, 1)$ and $\mathbf{p} = (0.4, 0, 0)$, so $-\hat{\boldsymbol\omega} \times \mathbf{p} = (0, -0.4, 0)$.
> 2. Turning joint 1 carries every later axis along. The later joints must already have made their turns about their *home* axes.
> 3. With a fixed elbow the arm is one rigid triangle turning about the shoulder. The data give only its length and its angle, two numbers for four unknowns. Vary every joint, widely.

---

## Where to go next

- **Backward:** [[Homogeneous_Transformation]], [[Degrees_of_Freedom]]
- **Sideways:** [[DH_Parameters]], [[Product_of_Exponentials]], [[URDF]]
- **Forward:** [[Jacobian_Matrix]] asks how *fast* the hand moves, then [[Inverse_Kinematics]] runs the whole thing backwards

**Books**

- Lynch and Park, *Modern Robotics*, chapter 4: the product of exponentials, worked from start to finish
- Spong, Hutchinson and Vidyasagar, *Robot Modeling and Control*, chapter 3: the Denavit-Hartenberg way
- Murray, Li and Sastry, *A Mathematical Introduction to Robotic Manipulation*, chapters 2 and 3: screws and exponentials in full
- Featherstone, *Rigid Body Dynamics Algorithms*: how fast software does it
