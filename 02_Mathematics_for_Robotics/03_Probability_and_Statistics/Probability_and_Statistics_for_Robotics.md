---
title: Probability and Statistics for Robotics
description: "Reasoning when nothing is certain, taught at three depths: why readings wobble and success rates mislead, how to combine sensors and size a test, and the Bayes filter that lets a lost robot find itself."
tags:
  - mathematics
  - probability
  - statistics
  - bayesian-inference
  - state-estimation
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
  - "[[Bayesian_Inference]]"
  - "[[Kalman_Filter]]"
  - "[[Sensor_Fusion]]"
  - "[[Localization]]"
  - "[[Linear_Algebra_for_Robotics]]"
key_takeaways:
  - "A measurement is not a number. It is a number with a spread."
  - "Weigh each source by how much you trust it: by one over its variance."
  - "Averaging removes random noise. It never removes a constant error."
  - "A good success rate on few trials proves little."
sources:
  - "Broemeling, L. D. (2011). An Account of Early Statistical Inference in Arab Cryptology. https://search.worldcat.org/oclc/9970718930"
  - "Lynch, K. M. and Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. http://modernrobotics.org"
---

# Probability and Statistics for Robotics

**The question:** every sensor is a little wrong and every action a little off. How can a robot still make good decisions?

| Depth | You will be able to | You need |
|---|---|---|
| [Beginner](#beginner-feel-it) | Read a spread, and spot when a percentage misleads | Fractions and percentages |
| [Intermediate](#intermediate-use-it) | Combine two sensors, use Bayes' rule, and judge a robot test | Square roots, simple algebra |
| [Advanced](#advanced-derive-it) | Derive the fusion and error formulas, and build a filter that finds a lost robot | Calculus, matrices |

Stop at any depth. Each one is complete by itself.

> **Etymology.** *Probability* is from Latin *probare*, "to test": what is probable is what stands up to testing. *Statistics* once meant facts about the *state*. The practice is older than both words. In ninth-century Baghdad, al-Kindī broke secret messages by counting letters: the commonest symbol probably stands for the commonest letter. It is the oldest known use of statistical reasoning. The word *cipher* is itself Arabic, from *ṣifr* (صفر), "empty, zero". And *hazard*, first a dice game, is often traced to Arabic *az-zahr* (الزهر), "the die", though scholars dispute it.

---

## Beginner: feel it

### A reading is a spread, not a number

**Try this.** Measure your desk with a ruler, to the nearest millimetre, ten times. Start fresh each time. You probably won't get the same number every time.

A robot's sensors do the same. Here one sensor measures the same wall 400 times:

![Animation: single readings jump about, while the count of 400 readings forms a bell shape around the true distance](many_readings.svg)

No single reading can be trusted to the last digit, but the *pattern* is steady: most are near the middle, few are far out. So a careful robot stores two numbers, the middle and the **spread**.

### Small failures add up

A robot picks up a part correctly 99 times out of 100. That sounds excellent. What is the chance that it gets through 100 picks with no failure?

Two picks in a row both work with chance $0.99 \times 0.99$. For 100 picks, multiply 0.99 by itself 100 times:

$$
0.99^{100} \approx 0.37
$$

Only about one run in three.

![Chance of an unbroken run of picks, for robots that are right 90, 99 and 99.9 percent of the time](picks_in_a_row.svg)

This is why factories care about the difference between 99% and 99.9%.

### A warning is not a verdict

A camera checks 1,000 parts. It catches 90% of the bad ones, and wrongly flags 10% of the good ones. Only 2% of the parts are really bad. The camera flags a part. How likely is it to be bad?

Most people guess about 90%. Count the squares:

![A thousand squares. Of 116 flagged parts only 18 are bad](false_alarms.svg)

About 1 in 6. There are so many good parts that even a small share of them outnumbers the bad ones. When something is rare, most alarms about it are false.

**Check yourself**

1. A robot opens a door correctly 9 times in 10. What is the chance that it opens two doors in a row?
2. The camera above is used in a factory where *half* the parts are bad. Is a flag now more or less convincing?
3. Two sensors both read 50 cm. One spreads by 1 cm, the other by 5 cm. Which would you use near a person?

> [!success]- Answers
> 1. 0.9 × 0.9 = 0.81, or 81%.
> 2. Far more. Of 1,000 parts, 450 bad ones and 50 good ones are flagged, so a flag is right 9 times in 10. The same camera gives a different answer, because the starting point changed.
> 3. The one that spreads by 1 cm. The other could easily be 5 or even 10 cm wrong.

**Stop here** if you wanted the idea. **Go on** if you want to put numbers on trust.

---

## Intermediate: use it

### Measure the spread

Five readings of one distance, in metres: 0.50, 0.53, 0.49, 0.52, 0.51.

- **Mean:** add them and divide by 5. $\bar x = 0.51$ m.
- **Variance:** the average squared distance from the mean, dividing by $n - 1$:

$$
s^2 = \frac{(-0.01)^2 + 0.02^2 + (-0.02)^2 + 0.01^2 + 0^2}{5 - 1} = 0.00025 \text{ m}^2
$$

- **Standard deviation:** its square root, back in metres. $s = 0.016$ m.

We divide by $n - 1$ and not $n$ because the mean was fitted to the same readings, which makes them look slightly tidier than they are.

When many small, independent errors add up, the result tends to follow the bell-shaped **normal** (or Gaussian) curve. Then $\sigma$, the standard deviation, tells you how often to expect a miss:

![Bell curve: 68 percent within one sigma, 95 percent within two, 99.7 percent within three](one_two_three_sigma.svg)

### Averaging helps, up to a point

The average of $n$ independent readings has standard deviation $\sigma/\sqrt{n}$. Four readings halve the noise. A hundred cut it to a tenth.

But averaging cannot see a **bias**, an error that is the same every time:

![Error of an average against number of readings. Noise fades, a constant bias stays](limits_of_averaging.svg)

A sensor mounted half a centimetre too far back stays half a centimetre wrong forever. Noise is cured by averaging, bias by [[Sensor_Calibration_Techniques|calibration]].

### Combine two sensors

A camera says the cup is at 52 cm, give or take 2. A laser says 49 cm, give or take 1. Which do you believe? Both, weighted by trust. The weight of each is one over its variance:

$$
w_{\text{cam}} = \frac{1}{2^2} = 0.25, \qquad w_{\text{laser}} = \frac{1}{1^2} = 1
$$

$$
\hat x = \frac{0.25 \times 52 + 1 \times 49}{0.25 + 1} = 49.6 \text{ cm}, \qquad \hat\sigma = \frac{1}{\sqrt{0.25 + 1}} = 0.89 \text{ cm}
$$

![Two bell curves combine into one that is narrower than either](two_sensors_one_answer.svg)

The answer sits nearer the laser, and is *more certain than either sensor alone*. Even a poor sensor helps, provided its errors are independent and its spread is honest. This one calculation is the core of [[Sensor_Fusion]] and the [[Kalman_Filter]].

### Bayes' rule

Write $P(A \mid B)$ for "the chance of $A$, given that $B$ happened". The parts camera again:

$$
P(\text{bad} \mid \text{flag}) = \frac{P(\text{flag} \mid \text{bad})\,P(\text{bad})}{P(\text{flag})} = \frac{0.9 \times 0.02}{0.9 \times 0.02 + 0.1 \times 0.98} = 0.155
$$

The same 1 in 6, without counting squares. In words: **new belief = old belief × how well it explains the evidence**, rescaled so that the total is 1.

### How many trials are enough?

Your robot succeeds 9 times out of 10. Is it a 90% robot?

![Three tests with 90 percent success. The range of true rates they allow shrinks from 60 to 98 percent down to 88 to 92 percent](how_many_trials.svg)

After 10 trials, a true rate anywhere from 60% to 98% is still plausible. Halving the range takes about four times as many trials. And if you saw *no* failures in $n$ trials, the true failure rate could still be as high as about $3/n$ (the **rule of three**).

**Check yourself**

1. A flagged part goes past a second camera, just as good and independent of the first. It is flagged again. How likely is it to be bad now?
2. A third sensor reads 50 cm with $\sigma = 2$ cm. Add it to the 49.6 cm estimate.
3. A new gripper works 30 times out of 30. What can you honestly claim?

> [!success]- Answers
> 1. The old answer becomes the new starting point: $\frac{0.9 \times 0.155}{0.9 \times 0.155 + 0.1 \times 0.845} = 0.62$. Two weak witnesses are much better than one.
> 2. The weights are 1.25 and 0.25, so $\hat x = (1.25 \times 49.6 + 0.25 \times 50)/1.5 = 49.7$ cm and $\hat\sigma = 1/\sqrt{1.5} = 0.82$ cm.
> 3. That its failure rate is probably below about 3/30, or 10%. Not that it never fails.

**Stop here** if you can now combine sensors and judge a test. **Go on** if you want to know where the formulas come from.

---

## Advanced: derive it

### Three axioms and one definition

Probability rests on three rules (Kolmogorov, 1933): $P(A) \ge 0$; $P(\text{everything}) = 1$; and for events that cannot happen together, probabilities add. Conditional probability is a definition, $P(A \mid B) = P(A, B)/P(B)$. Write the joint probability both ways and Bayes' rule falls out:

$$
P(A \mid B)\,P(B) = P(A, B) = P(B \mid A)\,P(A)
$$

### Why weights are one over variance

Two independent readings $z_1, z_2$ of $x$ have Gaussian errors, and we start with no preference about $x$. Multiply the likelihoods and collect the exponent:

$$
p(x \mid z_1, z_2) \propto \exp\!\left(-\frac{(x - z_1)^2}{2\sigma_1^2} - \frac{(x - z_2)^2}{2\sigma_2^2}\right)
$$

The exponent is quadratic in $x$, so the result is Gaussian too. Its curvature gives the new variance, and the point where its slope is zero gives the new mean:

$$
\frac{1}{\hat\sigma^2} = \frac{1}{\sigma_1^2} + \frac{1}{\sigma_2^2}, \qquad \hat x = \hat\sigma^2\left(\frac{z_1}{\sigma_1^2} + \frac{z_2}{\sigma_2^2}\right)
$$

One over variance is called **information**, and information adds. Rewrite the mean as a correction and you have the scalar [[Kalman_Filter|Kalman]] update:

$$
\hat x = z_1 + K(z_2 - z_1), \qquad K = \frac{\sigma_1^2}{\sigma_1^2 + \sigma_2^2}
$$

Repeat it for each new reading, and the estimate closes in:

![Twenty noisy readings and a running estimate whose band narrows around the truth](estimate_closing_in.svg)

### From joint error to hand error

For several uncertain quantities at once, variance becomes a **covariance matrix** $\Sigma = E\big[(\mathbf{x} - \boldsymbol\mu)(\mathbf{x} - \boldsymbol\mu)^T\big]$. Small joint errors $\delta\mathbf{q}$ move the hand by $\delta\mathbf{x} \approx J\,\delta\mathbf{q}$, so

$$
\Sigma_x = E\big[J\,\delta\mathbf{q}\,\delta\mathbf{q}^T J^T\big] = J\,\Sigma_q\,J^T
$$

Take the two-link arm from [[Linear_Algebra_for_Robotics|Linear Algebra]], forearm up, with independent errors of 0.02 rad in each joint:

$$
\Sigma_x = 0.02^2 \begin{bmatrix} 0.18 & -0.12 \\ -0.12 & 0.16 \end{bmatrix} \text{ m}^2
$$

![Joint errors spread the hand into a tilted oval, matched by the oval computed from the Jacobian](joint_error_to_hand_error.svg)

The errors are independent at the joints but *correlated* at the hand: too far left tends to come with too high. The oval's axes are the eigenvectors of $\Sigma_x$. One warning: in two dimensions a two-sigma oval holds about 86% of the points, not 95%.

### The Bayes filter: finding yourself

A robot has a map of a corridor with three doors, and no idea where it is. It keeps a belief: one probability per cell. Two steps repeat forever.

```mermaid
flowchart LR
    B["Belief"] -->|"move"| P["Predict: shift and blur"]
    P -->|"look"| U["Update: multiply by how well<br/>each place explains the view"]
    U -->|"rescale to 1"| B
```

$$
\overline{\text{bel}}(x_t) = \sum_{x_{t-1}} P(x_t \mid u_t, x_{t-1})\,\text{bel}(x_{t-1}), \qquad
\text{bel}(x_t) = \eta\,P(z_t \mid x_t)\,\overline{\text{bel}}(x_t)
$$

Here $u_t$ is the motion command, $z_t$ the observation, and $\eta$ rescales the total to 1. The recursion assumes that the present state holds all that matters about the past (the **Markov** assumption).

![Belief over a corridor in four stages: flat, three peaks at the doors, shifted and blurred, then one clear peak](finding_itself_in_a_corridor.svg)

Seeing one door leaves three candidates. Rolling three cells and seeing *another* door leaves one, because only one pair of doors is three cells apart. Change how the belief is stored and you get the famous filters:

| Belief stored as | Filter |
|---|---|
| One number per cell | Histogram filter (the one above) |
| A mean and covariance | [[Kalman_Filter]]; extended or unscented versions for curved models |
| A cloud of samples | Particle filter, used in [[Localization]] |

### Which single answer?

| Estimate | Picks | Note |
|---|---|---|
| Maximum likelihood (MLE) | The $x$ that best explains the data | Ignores what you knew before |
| Maximum a posteriori (MAP) | The peak of the belief | Adds the prior |
| Minimum mean squared error (MMSE) | The mean of the belief | Can land between two peaks, where the robot surely is not |

### Verify it

Install with `pip install numpy`.

```python
import numpy as np
rng = np.random.default_rng(0); N = 200_000

# 1. Parts camera: simulate instead of using Bayes' rule
bad = rng.random(N) < 0.02
flag = np.where(bad, rng.random(N) < 0.9, rng.random(N) < 0.1)
print("bad, given a flag   ", round(bad[flag].mean(), 3))

# 2. Fusing camera and laser: is the claimed spread honest?
cam, laser = rng.normal(50, 2, N), rng.normal(50, 1, N)
print("fused spread        ", ((0.25*cam + laser) / 1.25).std().round(2), "cm, predicted", round(1/np.sqrt(1.25), 2))

# 3. Hand error from joint error, through the full (curved) kinematics
q = np.array([0, np.pi/2]) + rng.normal(0, 0.02, (N, 2))
hand = np.c_[0.4*np.cos(q[:, 0]) + 0.3*np.cos(q.sum(1)), 0.4*np.sin(q[:, 0]) + 0.3*np.sin(q.sum(1))]
J = np.array([[-0.3, -0.3], [0.4, 0.0]]); S = 0.02**2 * J @ J.T
print("simulated cov / s^2 ", (np.cov(hand.T) / 0.02**2).round(2).tolist())
print("J J^T               ", (J @ J.T).round(2).tolist())
d = hand - hand.mean(0)
print("inside 2-sigma oval ", round((np.einsum("ij,jk,ik->i", d, np.linalg.inv(S), d) < 4).mean(), 2))

# 4. The lost robot
doors = np.isin(np.arange(20), [3, 6, 14])
see = lambda b: (lambda c: c / c.sum())(b * np.where(doors, 0.8, 0.1))
move = lambda b, k: 0.8*np.roll(b, k) + 0.1*np.roll(b, k + 1) + 0.1*np.roll(b, k - 1)
b = see(move(see(np.full(20, 1/20)), 3))
print("most likely cell    ", b.argmax(), "with probability", b.max().round(2))
```

Expected output:

```
bad, given a flag    0.152
fused spread         0.9 cm, predicted 0.89
simulated cov / s^2  [[0.18, -0.12], [-0.12, 0.16]]
J J^T                [[0.18, -0.12], [-0.12, 0.16]]
inside 2-sigma oval  0.87
most likely cell     6 with probability 0.52
```

The corridor is treated as a loop, so a robot leaving one end enters the other.

### Where it breaks

- **Shared errors.** Fusion assumes independence. Two cameras fooled by the same glare are one witness, not two, and counting them twice makes the robot overconfident.
- **Outliers.** Real sensors sometimes fail wildly, far more often than a Gaussian allows. Reject readings that disagree too strongly with the prediction, or use a heavier-tailed model.
- **Curvature.** $J\Sigma J^T$ is a straight-line approximation. With large errors, or near a [[Singularities|singularity]], the cloud bends like a banana and no oval fits.
- **A prior of zero.** Bayes' rule multiplies. If you give something probability 0, no evidence can ever bring it back.

**Check yourself**

1. In the corridor, what would the robot believe if it had rolled three cells and seen *no* door?
2. Two cameras share the same lens fault, so their errors are identical. What is the true spread of their average?
3. Show that the fused variance is always smaller than the smaller of the two.

> [!success]- Answers
> 1. Cells 9 and 17 become the favourites: three past the doors at 6 and 14, with no door there. Cell 6 drops, because a door should have been visible. Seeing nothing is evidence too.
> 2. The same as one camera, $\sigma$. The formula would claim $\sigma/\sqrt{2}$, and be wrong.
> 3. $1/\hat\sigma^2 = 1/\sigma_1^2 + 1/\sigma_2^2$ is larger than either term alone, so $\hat\sigma^2$ is smaller than either variance.

---

## Where to go next

- **Backward:** [[Linear_Algebra_for_Robotics|Linear Algebra]], [[Calculus_for_Robotics|Calculus]]
- **Sideways:** [[Bayesian_Inference]], [[Machine_Learning]]
- **Forward:** [[Kalman_Filter]], [[Sensor_Fusion]], [[Localization]], [[SLAM]]

**Books:** Sebastian Thrun, Wolfram Burgard and Dieter Fox, *Probabilistic Robotics*. Timothy Barfoot, *State Estimation for Robotics*. Kevin Murphy, *Probabilistic Machine Learning*.
