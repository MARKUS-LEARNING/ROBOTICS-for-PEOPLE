---
title: Homogeneous Transformation
description: "Position and direction in one object, taught at three depths: directions given step by step, the 4 by 4 matrix that chains frames from base to camera to cup, and the exponential that turns velocity into motion along an exact arc."
tags:
  - mathematics
  - spatial-math
  - kinematics
type: concept
level: beginner
depths:
  - beginner
  - intermediate
  - advanced
subfield:
  - kinematics-dynamics
  - mathematics
status: draft
author: Jordan_Smith
date: 2025-05-02
related:
  - "[[Rotation_Matrix]]"
  - "[[Forward_Kinematics]]"
  - "[[Pose_Representation]]"
  - "[[TF_and_Topic_Architecture]]"
  - "[[Lie_Groups]]"
key_takeaways:
  - "A pose is a turn and a shift: which way, and where."
  - "Chain poses by multiplying. Neighbouring frame labels must match."
  - "To undo a pose, reverse the order: shift back, then turn back."
  - "A small angle error becomes a large miss at a distance."
sources:
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
---

# Homogeneous Transformation

**The question:** the camera sees the cup, the camera sits on the hand, and the hand sits on the arm. So where is the cup for the robot?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | Follow directions from someone else's point of view, and undo them | A grid |
| [Intermediate](#intermediate-use-it) | Write a pose as one matrix, chain it and invert it | [[Rotation_Matrix]], intermediate section |
| [Advanced](#advanced-derive-it) | Turn a velocity into an exact motion, and move velocities between frames | [[Rotation_Matrix]], advanced section |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Homogeneous* is from Greek *homos*, "same", and *genos*, "kind": turning and shifting become the same kind of operation. *Transform* is Latin *trans-*, "across", and *forma*, "shape". *Pose* is from Latin *pausare*, "to halt": where something has come to rest.

---

## Beginner: feel it

### Whose left?

"The ball is three steps ahead and one to the left." That only helps if you know *whose* ahead and *whose* left.

A robot stands at $(2, 1)$ on a map and faces up. It reports: *ball, 3 ahead, 1 to my left*. Where is the ball on the map?

![A robot at (2, 1) facing up. The ball, 3 ahead and 1 left, is at (1, 4) on the map](ball_ahead_of_robot.svg)

Its "ahead" is the map's up, and its "left" is the map's left. Start at $(2, 1)$, go up 3 and left 1: the ball is at $(1, 4)$.

You did two things: you **turned** the robot's directions into map directions, and then you **shifted** by where the robot stands. A robot does exactly this, thousands of times a second. The pair "which way, and where" is called a **pose**.

### Chains

**Try this.** Close your eyes and touch your nose. Your brain knows where your nose is from your head, your shoulder from your body, your elbow from your shoulder, and your fingertip from your elbow. It follows a chain.

A robot arm does the same:

![A chain of frames from base to elbow to hand to camera to cup](chain_of_frames.svg)

Each link is simple. Following all of them answers the question no single part could.

### Undoing

You put on socks, then shoes. To undo it, you take off the shoes *first*. Poses are the same. If you turned left and then walked 3 steps, you get back by walking back 3 steps and *then* turning right.

**Check yourself**

1. A robot at $(1, 1)$ faces right. It sees a ball 2 ahead and 1 to its *right*. Where is the ball on the map?
2. You turned right, walked 5 steps, turned left and walked 2. How do you get home?
3. A camera on a tall pole is bumped by one degree. Which looks more wrong: a cup at its foot, or a car far away?

> [!success]- Answers
> 1. At $(3, 0)$. Ahead is the map's right, and its right is the map's down.
> 2. Walk back 2, turn right, walk back 5, turn left. Everything reversed, in reverse order.
> 3. The car. The same small angle sweeps a bigger distance the farther you look.

**Stop here** if you wanted the picture. **Go on** if you want to calculate.

---

## Intermediate: use it

### One matrix for both

Turning is a multiplication and shifting is an addition: $\mathbf{p}_a = R_{ab}\,\mathbf{p}_b + \mathbf{t}_{ab}$. Chain a few of those and the brackets pile up. The trick is to add a 1 below every point, so that the shift becomes a multiplication too:

$$
\begin{bmatrix} \mathbf{p}_a \\ 1 \end{bmatrix} = \underbrace{\begin{bmatrix} R_{ab} & \mathbf{t}_{ab} \\ \mathbf{0} & 1 \end{bmatrix}}_{T_{ab}} \begin{bmatrix} \mathbf{p}_b \\ 1 \end{bmatrix}
$$

$T_{ab}$ says where frame $b$ sits as seen from $a$: its axes in $R_{ab}$, its origin in $\mathbf{t}_{ab}$. The robot and the ball again:

$$
\begin{bmatrix} 0 & -1 & 2 \\ 1 & 0 & 1 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 3 \\ 1 \\ 1 \end{bmatrix} = \begin{bmatrix} 1 \\ 4 \\ 1 \end{bmatrix}
$$

In three dimensions $T$ is $4 \times 4$ and nothing else changes.

**Points and directions.** Put 1 below a *point* and it is turned and shifted. Put 0 below a *direction*, such as a velocity or a surface normal, and it is only turned.

### Chain it

$$
T_{\text{base,cup}} = T_{\text{base,hand}}\;T_{\text{hand,cam}}\;T_{\text{cam,cup}}
$$

Neighbouring labels match and cancel. Read it aloud: "cup from camera, camera from hand, hand from base".

```mermaid
flowchart LR
    B["base"] -->|"joint angles"| H["hand"]
    H -->|"calibrated once"| C["camera"]
    C -->|"image processing"| U["cup"]
```

Each arrow comes from a different place and has its own errors. In ROS 2 (Robot Operating System 2), the `tf2` library stores this tree and multiplies along it for you: see [[TF_and_Topic_Architecture]].

**Example.** The two-link arm holds its forearm up, so the hand is at $(0.4, 0.3)$ m and faces up, a quarter turn from the base. The hand's sensor finds a cup 0.1 m ahead and 0.2 m to its right, at $(0.1, -0.2)$. For the base:

$$
\mathbf{p} = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}\begin{bmatrix} 0.1 \\ -0.2 \end{bmatrix} + \begin{bmatrix} 0.4 \\ 0.3 \end{bmatrix} = \begin{bmatrix} 0.6 \\ 0.4 \end{bmatrix} \text{ m}
$$

### Undo it

Solve $\mathbf{p}_a = R\,\mathbf{p}_b + \mathbf{t}$ for $\mathbf{p}_b$: shift back, then turn back.

$$
T^{-1} = \begin{bmatrix} R^T & -R^T\mathbf{t} \\ \mathbf{0} & 1 \end{bmatrix}
$$

It is not enough to flip the sign of $\mathbf{t}$. The shift must be turned as well.

### Small angles, big misses

An angle error grows with distance. Being off by $\delta$ radians at reach $r$ misses by about $r\,\delta$:

![Miss at the hand against reach for angle errors of half, one and two degrees](small_angle_big_miss.svg)

One degree at 0.8 m is already 14 mm, more than enough to miss a screw hole. That is why the camera-to-hand arrow above deserves a careful calibration.

**Check yourself**

1. The robot at $(2, 1)$ faces up. Where is the map's origin, as the robot sees it?
2. The same robot feels wind along its own "ahead", $(1, 0)$. Which way is that on the map?
3. A tracker gives $T_{\text{world,robot}}$ and $T_{\text{world,cup}}$. What does the robot need in order to reach, and how do you get it?

> [!success]- Answers
> 1. $-R^T\mathbf{t} = (-1, 2)$: one step behind it and two to its left.
> 2. Up, $(0, 1)$. It is a direction, so it is turned but not shifted.
> 3. $T_{\text{robot,cup}} = T_{\text{world,robot}}^{-1}\,T_{\text{world,cup}}$.

**Stop here** if you can now chain and undo poses. **Go on** if you want motion.

---

## Advanced: derive it

### A group of motions

Multiply two transforms:

$$
\begin{bmatrix} R_1 & \mathbf{t}_1 \\ \mathbf{0} & 1 \end{bmatrix}\begin{bmatrix} R_2 & \mathbf{t}_2 \\ \mathbf{0} & 1 \end{bmatrix} = \begin{bmatrix} R_1R_2 & R_1\mathbf{t}_2 + \mathbf{t}_1 \\ \mathbf{0} & 1 \end{bmatrix}
$$

The result has the same form, every element has an inverse, and the identity belongs. So these matrices form a group, $SE(3)$, the **special Euclidean group**: three degrees of freedom for turning and three for shifting. It is not a plain product of the two, because $\mathbf{t}_2$ gets turned by $R_1$ on the way.

### Velocity has six numbers

Differentiate as for rotations, and look at $T^{-1}\dot T$:

$$
T^{-1}\dot T = \begin{bmatrix} [\boldsymbol\omega_b]_\times & \mathbf{v}_b \\ \mathbf{0} & 0 \end{bmatrix} = [\mathcal{V}_b], \qquad \mathcal{V}_b = \begin{bmatrix} \boldsymbol\omega_b \\ \mathbf{v}_b \end{bmatrix}
$$

$\mathcal{V}_b$ is the **body twist**: angular and linear velocity together, as measured by someone riding along. If it stays constant for a time $h$, the motion is exact:

$$
T(t + h) = T(t)\,e^{[\mathcal{V}_b]h}
$$

For a wheeled robot driving at speed $v$ while turning at rate $\omega$, the exponential works out to an arc:

$$
\Delta x = \frac{v}{\omega}\sin\omega h, \qquad \Delta y = \frac{v}{\omega}(1 - \cos\omega h), \qquad \Delta\theta = \omega h
$$

![A robot driving a circle. Straight steps drift off the path, the exponential stays on it](arc_or_steps.svg)

Straight steps assume that the robot drives first and turns afterwards. It does both at once.

### Moving a velocity between frames

A camera is bolted to a hand. The hand's twist is known. What is the camera's? They are one rigid body, yet their velocities differ, because turning about a distant point also moves you. With $T_{ab} = (R, \mathbf{t})$:

$$
\mathcal{V}_a = \begin{bmatrix} R & 0 \\ [\mathbf{t}]_\times R & R \end{bmatrix}\mathcal{V}_b
$$

This $6 \times 6$ matrix is the **adjoint** of $T_{ab}$. Its lower-left block is that extra motion: a lever arm crossed with an angular velocity. Its transpose moves forces between frames, for the same reason that $J^T$ does in [[Torque_and_Force_Calculations|the torque note]]: power is the same whichever frame you measure it in.

### Verify it

Install with `pip install numpy scipy`.

```python
import numpy as np
from scipy.linalg import expm

def pose(angle, x, y):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])
def inverse(T):
    R, t = T[:2, :2], T[:2, 2]; out = np.eye(3)
    out[:2, :2], out[:2, 2] = R.T, -R.T @ t
    return out

robot = pose(np.pi/2, 2, 1)
print("ball on the map     ", (robot @ [3, 1, 1])[:2].round(2))
print("origin, robot's view", (inverse(robot) @ [0, 0, 1])[:2].round(2))

# The two-link arm is four simple poses: turn, slide, turn, slide
def hand(q1, q2, L1=0.4, L2=0.3):
    return pose(q1, 0, 0) @ pose(0, L1, 0) @ pose(q2, 0, 0) @ pose(0, L2, 0)
rng = np.random.default_rng(0); Q = rng.uniform(-3, 3, (500, 2))
print("chain equals trig   ", all(np.allclose(hand(a, b)[:2, 2], [0.4*np.cos(a) + 0.3*np.cos(a+b), 0.4*np.sin(a) + 0.3*np.sin(a+b)]) for a, b in Q))

# Drive a circle of radius 1 m for 5 s: straight steps against the exponential
v, w, h = 1.0, 1.0, 0.5; twist = np.array([[0, -w, v], [w, 0, 0], [0, 0, 0]])
steps = exact = np.eye(3)
for _ in range(10):
    steps = steps @ pose(0, v*h, 0) @ pose(w*h, 0, 0)
    exact = exact @ expm(twist * h)
truth = np.array([np.sin(5), 1 - np.cos(5)])
print("miss, straight steps", np.linalg.norm(steps[:2, 2] - truth).round(2), "m")
print("miss, exponential   ", np.linalg.norm(exact[:2, 2] - truth).round(2), "m")
```

Expected output:

```
ball on the map      [1. 4.]
origin, robot's view [-1.  2.]
chain equals trig    True
miss, straight steps 0.3 m
miss, exponential    0.0 m
```

### Where it breaks

- **Old transforms.** A pose is only true at one moment. A robot moving at 1 m/s with a camera image 50 ms old is 5 cm out before any other error. Ask for the transform *at the time of the image*.
- **Direction of the label.** Some libraries store where $b$ is in $a$, others the map that takes $a$-points to $b$. One is the inverse of the other. Test with one point you can check by hand.
- **Unknown links.** The hand-to-camera pose cannot be measured well with a ruler. **Hand-eye calibration** moves the arm to several poses, watches a fixed target, and solves $AX = XB$ for it. See [[Sensor_Calibration_Techniques]].
- **Mixed units.** The size of a twist adds radians per second to metres per second. Weigh them before you compare or minimise.

**Check yourself**

1. When do two transforms give the same result in either order?
2. What do the arc formulas become as $\omega \to 0$, and why must code handle that case separately?
3. A hand turns at 2 rad/s about its own origin. A camera sits 0.1 m from it, at right angles to the axis. How fast is the camera moving?

> [!success]- Answers
> 1. When both are pure shifts, for example, or both turn about the same axis, with or without sliding along it. In general they do not.
> 2. $\Delta x \to vh$ and $\Delta y \to 0$, a straight line. The formulas divide by $\omega$, so near zero a computer would give nonsense or an error. Use the limit or a series instead.
> 3. $2 \times 0.1 = 0.2$ m/s, although the hand's origin is not moving at all. That is the lower-left block of the adjoint.

---

## Where to go next

- **Backward:** [[Rotation_Matrix]]
- **Sideways:** [[Pose_Representation]], [[TF_and_Topic_Architecture]]
- **Forward:** [[Forward_Kinematics]] chains one transform per joint, then [[Product_of_Exponentials]] and [[Lie_Groups]]
