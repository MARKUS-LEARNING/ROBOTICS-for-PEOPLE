---
title: Torque and Force Calculations
description: "How much torque each joint of a robot arm needs to hold, push and move a load. Taught at three depths: the feel of leverage, the working equations, and the derivation with a simulator check."
tags:
  - dynamics
  - forces
  - manipulator-arm
  - physics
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
date: 2026-12-26
related:
  - "[[Torque]]"
  - "[[Statics]]"
  - "[[Jacobian_Matrix]]"
  - "[[Dynamics]]"
  - "[[Friction]]"
key_takeaways:
  - "Torque is force times the perpendicular distance to the axis. Distance costs as much as weight."
  - "For a force at the hand, joint torques are the Jacobian transpose times that force."
  - "Holding torque is only part of the answer. Accelerating the arm costs extra."
sources:
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
  - "Google DeepMind (2026). MuJoCo documentation: Python bindings. https://mujoco.readthedocs.io/en/stable/python.html"
  - "Abattouy, M. (2001). Greek Mechanics in Arabic Context: Thabit ibn Qurra, al-Isfizari and the Arabic Traditions of Aristotelian and Euclidean Mechanics. https://cambridge.org/core/journals/science-in-context/article/greek-mechanics-in-arabic-context-thabit-ibn-qurra-alisfizari-and-the-arabic-traditions-of-aristotelian-and-euclidean-mechanics/D2D3FB5EE31A2F482E8E96880E12FDD8"
---

# Torque and Force Calculations

**The question:** how hard must each joint of a robot arm twist to hold, push or move something?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | Predict which pose is harder to hold, and by how much | Multiplication |
| [Intermediate](#intermediate-use-it) | Calculate the torque at every joint and check a motor against it | Sine, cosine, matrices |
| [Advanced](#advanced-derive-it) | Derive the equations, verify them in a simulator, and say where they fail | Calculus, [[Jacobian_Matrix\|Jacobians]] |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Torque* is from Latin *torquēre*, "to twist", also the root of *torsion*. The idea is older than the word: it is the law of the lever. In Arabic a balance is a *mīzān* (ميزان), from the root *w-z-n* (و ز ن), "to weigh", with the prefix *mi-* that marks a tool: "the thing you weigh with". Thābit ibn Qurra (died 901) proved the law of the lever in his book on the *qarasṭūn*, the steelyard, a balance with unequal arms. A robot arm holding a load is a steelyard whose counterweight is a motor.

![A steelyard balance beside a robot arm. The motor's torque does the job of the counterweight](steelyard_and_arm.svg)

---

## Beginner: feel it

**Try this.** Hold a full water bottle against your chest. Now hold it out at arm's length. The bottle weighs the same, but your shoulder works much harder.

![The same 1 kg bottle held near and far. Three times the distance takes three times the effort](near_and_far.svg)

What changed is the distance. A turning effort depends on two things:

$$
\text{torque} = \text{force} \times \text{distance from the joint}
$$

Measure the distance at a right angle to the force. For a hanging weight, that is the *sideways* distance from the joint.

**With numbers.** Gravity pulls on each kilogram with about 9.81 newtons (N). Hold 1 kg at 0.5 m from the shoulder:

$$
9.81 \times 0.5 \approx 4.9 \text{ newton-metres (N}{\cdot}\text{m)}
$$

- Twice the weight gives twice the torque.
- Twice the reach also gives twice the torque.
- A weight hanging straight below the joint gives zero torque, because its sideways distance is zero.

Watch the third point happen. The arm is 0.5 m long and holds 1 kg:

![Animation: an arm swings from hanging down to straight up while a dot traces the torque, highest when level](torque_as_the_arm_swings.svg)

This is why robot arms fold up to carry heavy things, and why engineers put heavy motors near the base.

**Check yourself**

1. How much torque holds 2 kg at 0.3 m?
2. Why is a shopping bag easier to carry with your arm hanging down?
3. You push a door directly toward its hinges. Why doesn't it swing?

> [!success]- Answers
> 1. 2 × 9.81 × 0.3 ≈ 5.9 N·m.
> 2. The bag hangs almost directly below your shoulder, so its sideways distance is close to zero.
> 3. The force points through the hinge, so its distance from the hinge is zero, and so is the torque.

**Stop here** if you wanted the idea. **Go on** if you want to choose a motor.

---

## Intermediate: use it

### Holding against gravity

Each joint holds up everything beyond it. Add up weight times horizontal distance for every part past that joint.

![A straight two-link arm held level, with the weight of each part and its distance from the shoulder](two_link_arm_torque.svg)

The links are 0.4 m and 0.3 m long, and each link's weight acts at its middle. With the arm straight and level:

$$
\tau_{\text{shoulder}} = 9.81\,(2 \times 0.20 + 1 \times 0.55 + 1.5 \times 0.70) = 19.62 \text{ N}{\cdot}\text{m}
$$

$$
\tau_{\text{elbow}} = 9.81\,(1 \times 0.15 + 1.5 \times 0.30) = 5.89 \text{ N}{\cdot}\text{m}
$$

Almost half of the shoulder's effort goes into holding up the arm itself.

### Pushing on something

For a force $\mathbf{F}$ that the hand applies to the world, the joint torques are

$$
\boldsymbol{\tau} = J(\mathbf{q})^T \mathbf{F}
$$

The [[Jacobian_Matrix|Jacobian]] $J$ turns joint speeds into hand speed. Its transpose carries force the other way, from hand to joints. For this arm, with angles measured from horizontal:

$$
J = \begin{bmatrix} -L_1 s_1 - L_2 s_{12} & -L_2 s_{12} \\ L_1 c_1 + L_2 c_{12} & L_2 c_{12} \end{bmatrix}
$$

Here $s_1 = \sin q_1$, $c_{12} = \cos(q_1 + q_2)$, and so on.

**Check it.** To hold only the payload, the hand pushes up with $\mathbf{F} = [0,\ 14.715]^T$ N. With the arm straight and level, $\boldsymbol{\tau} = [0.7 \times 14.715,\ 0.3 \times 14.715] = [10.30,\ 4.41]$ N·m. These match the payload terms in the sums above.

### From joint to motor

A gearbox with ratio $N$ and efficiency $\eta$ multiplies torque and divides speed:

```mermaid
flowchart LR
    M["Motor: fast, weak<br/>0.49 N·m"] --> G["Gearbox 50 : 1<br/>80% efficient"] --> J["Shoulder joint: slow, strong<br/>19.6 N·m"]
```

$$
\tau_{\text{motor}} = \frac{\tau_{\text{joint}}}{N \eta}
$$

With $N = 50$ and $\eta = 0.8$, the shoulder needs $19.62 / 40 = 0.49$ N·m at the motor. That is for holding still. Moving needs more, as the advanced section shows, and a motor that holds a load all day must do it within its *continuous* rating, not its peak rating.

**Check yourself**

1. The upper arm stays level and the forearm points straight up. Find both holding torques.
2. The shoulder can supply at most 25 N·m. What payload can the straight, level arm hold?
3. The arm is straight and level, and the hand pushes forward with 20 N, along the arm. What torque does that push need?

> [!success]- Answers
> 1. Everything past the elbow now sits 0.4 m from the shoulder. Shoulder: 9.81 × (0.4 + 0.4 + 0.6) = 13.73 N·m. Elbow: 0.
> 2. The links alone need 9.81 × 0.95 = 9.32 N·m. That leaves 15.68 N·m, so 15.68 / (9.81 × 0.7) ≈ 2.28 kg, with no margin left for moving.
> 3. None. With $q_1 = q_2 = 0$ the top row of $J$ is zero. The structure carries the push, not the motors. You use the same trick when you lock your elbows to push a car.

**Stop here** if you can now size a holding torque. **Go on** if you want to know why it works, and what motion adds.

---

## Advanced: derive it

### Why the transpose

Assume no friction and no change in stored energy. Then the power put in at the joints equals the power delivered at the hand:

$$
\boldsymbol{\tau}^T \dot{\mathbf{q}} = \mathbf{F}^T \mathbf{v} = \mathbf{F}^T J \dot{\mathbf{q}}
$$

This holds for every $\dot{\mathbf{q}}$, so $\boldsymbol{\tau}^T = \mathbf{F}^T J$, which gives $\boldsymbol{\tau} = J^T \mathbf{F}$. No geometry was needed. The result is the principle of virtual work, and it holds for any serial arm.

At a [[Singularities|singularity]], $J$ loses rank. Some hand velocity becomes impossible, and in that same direction $J^T \mathbf{F} = 0$: the arm resists a force with no joint torque. Question 3 above was a singular pose.

### What motion adds

The full equation of motion is

$$
\boldsymbol{\tau} = M(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{c}(\mathbf{q}, \dot{\mathbf{q}}) + \mathbf{g}(\mathbf{q}) + J^T \mathbf{F}
$$

For the two-link arm, let $l_i$ be the distance to each link's centre of mass, $I_i$ its inertia about that centre, and $m_p$ the payload. The Euler-Lagrange equations give

$$
M = \begin{bmatrix} a + 2b\,c_2 & d + b\,c_2 \\ d + b\,c_2 & d \end{bmatrix}, \qquad
\mathbf{c} = b\,s_2 \begin{bmatrix} -\dot q_2 (2\dot q_1 + \dot q_2) \\ \dot q_1^2 \end{bmatrix}
$$

with

- $a = I_1 + I_2 + m_1 l_1^2 + m_2 (L_1^2 + l_2^2) + m_p (L_1^2 + L_2^2)$
- $b = m_2 L_1 l_2 + m_p L_1 L_2$
- $d = I_2 + m_2 l_2^2 + m_p L_2^2$

### Verify it

Never trust a hand derivation on its own. This compares the equations with MuJoCo, a physics simulator, at 1,000 random states. Install with `pip install numpy mujoco`.

```python
import numpy as np, mujoco

L1, L2, m1, m2, mp, G = 0.4, 0.3, 2.0, 1.0, 1.5, 9.81
l1, l2 = L1 / 2, L2 / 2                                # centres of mass at mid-link
I1, I2 = m1 * L1**2 / 12, m2 * L2**2 / 12              # thin rods

def torque(q, qd, qdd):
    c2, s2 = np.cos(q[1]), np.sin(q[1])
    a = I1 + I2 + m1*l1**2 + m2*(L1**2 + l2**2) + mp*(L1**2 + L2**2)
    b = m2*L1*l2 + mp*L1*L2
    d = I2 + m2*l2**2 + mp*L2**2
    M = np.array([[a + 2*b*c2, d + b*c2], [d + b*c2, d]])
    c = b * s2 * np.array([-qd[1] * (2*qd[0] + qd[1]), qd[0]**2])
    g2 = G * (m2*l2 + mp*L2) * np.cos(q[0] + q[1])
    g1 = G * (m1*l1 + (m2 + mp)*L1) * np.cos(q[0]) + g2
    return M @ qdd + c + np.array([g1, g2])

XML = f"""<mujoco><option gravity="0 0 -{G}"/><worldbody><body>
  <joint type="hinge" axis="0 -1 0"/>
  <inertial pos="{l1} 0 0" mass="{m1}" diaginertia="{I1} {I1} {I1}"/>
  <body pos="{L1} 0 0"><joint type="hinge" axis="0 -1 0"/>
    <inertial pos="{l2} 0 0" mass="{m2}" diaginertia="{I2} {I2} {I2}"/>
    <body pos="{L2} 0 0"><inertial pos="0 0 0" mass="{mp}" diaginertia="1e-9 1e-9 1e-9"/></body>
  </body></body></worldbody></mujoco>"""
model = mujoco.MjModel.from_xml_string(XML); data = mujoco.MjData(model)

def simulator(q, qd, qdd):
    data.qpos[:], data.qvel[:], data.qacc[:] = q, qd, qdd
    mujoco.mj_inverse(model, data)
    return data.qfrc_inverse.copy()

rng = np.random.default_rng(0)
worst = max(np.abs(torque(*s) - simulator(*s)).max() for s in rng.uniform(-3, 3, (1000, 3, 2)))
still = np.zeros(2)
print("hold, level     ", torque(still, still, still).round(2))
print("hold, forearm up", torque(np.array([0, np.pi/2]), still, still).round(2))
print("lift at 4 rad/s2", torque(still, still, np.array([4.0, 0.0])).round(2))
print("agrees with MuJoCo:", worst < 1e-6)
```

Expected output:

```
hold, level      [19.62  5.89]
hold, forearm up [13.73  0.  ]
lift at 4 rad/s2 [24.23  7.51]
agrees with MuJoCo: True
```

Lifting from the level pose at only 4 rad/s² raises the shoulder torque from 19.62 to 24.23 N·m, 23% more than holding still. Size motors for the motion, not just the pose.

![Bars splitting the shoulder torque into arm, payload and acceleration, for holding and for lifting](shoulder_torque_budget.svg)

### Where it breaks

- **Friction.** Gearboxes can absorb a large share of motor torque, and the loss depends on direction, speed and temperature. See [[Friction]].
- **Rotor inertia.** A motor's own rotor inertia appears at the joint multiplied by $N^2$. With high gear ratios it can outweigh the link inertia, and the model above leaves it out.
- **Flexing.** Joints twist under load, so the hand sags even when the encoders read correctly.
- **Contact.** $\mathbf{F}$ is rarely known. Robots measure it with a force/torque sensor or estimate it from motor current, and both are noisy.

**Check yourself**

1. The shoulder has a stiffness of 5,000 N·m/rad. How far does the hand sag in the straight, level pose, counting only the shoulder?
2. In the equation for $\mathbf{c}$, why is the elbow term $b\,s_2\,\dot q_1^2$ zero when the arm is straight?
3. Change `mp` to 0 and run the code again. How does the extra torque for lifting compare?

> [!success]- Answers
> 1. 19.62 / 5000 = 0.0039 rad. Over 0.7 m that is about 2.7 mm, invisible to an encoder on the motor side.
> 2. With $q_2 = 0$, the centrifugal pull on the forearm points along the arm, straight through the elbow, so it has no lever arm there. It is the beginner's door-hinge question again.
> 3. Without the payload, lifting adds 1.67 N·m instead of 4.61 N·m. The payload is only a third of the moving mass, but it sits farthest out, and inertia grows with distance squared.

---

## Where to go next

- **Backward:** [[Torque]], [[Statics]]
- **Sideways:** [[Actuator]], [[Friction]]
- **Forward:** [[Dynamics]], [[Newton-Euler_Equations]]
