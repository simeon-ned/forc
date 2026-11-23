<!-- present -->

## Correcting the training distribution

Behavior cloning learns from states visited by the expert. Dataset Aggregation, or DAgger, asks the expert what to do at states visited by the learner. Start from an initial demonstration dataset, train a policy, roll it out, query expert actions at its visited observations or states, aggregate those new labels, and retrain.

<!-- end present -->

The distinction between acting and labeling is essential. If the expert acts for the entire rollout, the dataset remains concentrated on expert trajectories. A mixture policy can use the expert with probability $\beta_i$ during early iterations, but the student must eventually generate its own state distribution.


<details class="derivation">
<summary>Which distribution is the learner trying to improve on?</summary>

For a horizon $T$, write $d_\pi=T^{-1}\sum_{t=0}^{T-1}d_\pi^t$ for the average distribution of states visited by policy $\pi$. Closed-loop action disagreement is $\mathbb E_{s\sim d_\pi}[\ell(\pi(s),\pi_E(s))]$. Expert demonstrations instead sample $d_{\pi_E}$. At round $i$ the behavior policy $\beta_i$ collects states and the expert labels them. If rounds contribute equally many samples, pooled training approximates
$$\frac1n\sum_{i=1}^n\mathbb E_{s\sim d_{\beta_i}}[\ell(\pi(s),\pi_E(s))].$$
As the learner takes over, the new terms include states caused by its own errors. This explains what aggregation changes and why counting expert queries matters when comparing policies. Ross, Gordon and Bagnell give the no-regret argument and its assumptions. [@dagger-paper]

</details>

<!-- present -->

## A concrete training loop

1. Fit the student to the accumulated dataset.
2. Reset the environment to a declared training initial-state distribution.
3. Select student or expert action according to the current mixture schedule.
4. Record the current observation and the expert's label at that state.
5. Add the labeled episode to the dataset.
6. Select the final policy using held-out rollout evaluation.

<!-- end present -->

The practice implements the pure-student rollout variant after initialization. The expert is a simulation controller, so labels are inexpensive. On hardware, an expert may be a human or a slow optimization procedure, and queries may be costly or unsafe.

<!-- present -->

## Fair comparisons

Each pass through the loop costs expert time. To measure what aggregation buys for that effort, compare BC and DAgger under a declared expert-label budget. Report both the number of episodes and the number of queries. Evaluate every saved policy on the same independent initial states and disturbances. Do not tune the mixture schedule on the final test set.

<!-- end present -->

Aggregation changes which states dominate the loss. A large old dataset can dilute recent failure-state labels; aggressive reweighting can forget nominal behavior. Either design is an additional algorithm choice, and should be recorded.

<!-- present -->

## Worked boundary case

Even a perfectly labeled observation can arrive too late for recovery. Suppose the student reaches a state from which the actuator cannot prevent failure. The expert label can still be well-defined, but no algorithm can turn that state into a successful recovery if the physics forbids it. Aggregation may help the student avoid entering it in future episodes. It cannot guarantee recovery at every labeled state.

<!-- end present -->

Likewise, if the student's feature class cannot represent the expert, collecting more labels may not eliminate error. Our small polynomial student exposes this issue. Inspect whether additional rounds reduce rollout cost, merely reduce training loss, or change neither.

<!-- present -->

## Exercise and answer guide

A student collects 1,000 new observations but stores its own actions as labels. Has it implemented DAgger? **No.** It has reinforced its current decisions rather than obtained corrective expert labels.

<!-- end present -->

Next ask why a DAgger curve might get worse after an iteration. Possible explanations include finite data, optimization error, a mismatched student class, inconsistent expert labels, or evaluation noise. The algorithmic idea motivates collecting better-distributed supervision; it is not a promise of monotonically improving every finite experiment.

Read the learning sections of the manipulation notes for broader policy-learning context [@mit-manipulation].

### Decide who drove and who supplied the label

At one student-visited state take $p=0.4$ m and $v=0.6$ m/s. Suppose the learner coasts with $u=0$. The P06 expert asks for $\operatorname{clip}(-2(0.4)-1.5(0.6),-1.5,1.5)=-1.5$ m/s². With a 50 ms hold, the learner produces the next state $(0.43,0.6)$. If the expert actually drove, the next state would instead be $(0.428125,0.525)$. The new training row is $((0.4,0.6),-1.5)$ in either case. The next observation depends on who drove. Recording the state *after* executing the chosen action and pairing it with this label would silently shift every correction by one sample.

The reason to collect these rows is sequential. For intuition, let a learner have an independent 1% chance per tick of making its first meaningful error while it remains on an expert trajectory. Over 100 ticks, the chance of at least one such error is $1-0.99^{100}\approx0.63$. Future states can then resemble the learner's recovery attempts. Independence is an illustrative assumption here. The DAgger paper develops a more general analysis in terms of policy-induced state distributions. [@dagger-paper]

<!-- present -->

### What did aggregation change in the course run?

<figure class="lecture-figure"><img src="images/aggregation.png" alt="Two curves show expert validation error and student rollout cost over four fits as expert labels increase."><figcaption>P06, seed 7. The first point is BC. Each later point adds 1,200 labels from learner rollouts; the dotted line is the expert's cost on the same evaluation starts.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** Which comparison would separate the effect of student rollouts from the extra labels? Fix the query budget and initial-state distribution. Let the expert drive in one condition and the learner drive in the other. Use the same held-out starts.

<!-- end discuss -->

### Explain a result that goes the other way

At 1,200 labels the default policy scores 0.349 mean cost per step on the held-out rollouts. After three aggregation rounds the cost is 0.378. Lower is better. The student uses a small polynomial feature set and the expert clips its output. The added states also come from a wider reset distribution. These facts suggest hypotheses about which regions the fit sacrifices. The two curves alone cannot assign a cause. Also notice that the expert itself scores about 0.350. It is a saturated hand-designed law, so a tiny improvement over its score is possible on the chosen task cost.

**Design a fair follow-up.** Give BC and DAgger the same 4,800 expert queries. Draw training resets from the same wider distribution in both experiments. In one condition let the expert drive every episode. In the other, let the student drive after the initial fit while the expert labels. Keep evaluation starts paired and compare cost together with per-region action error. This isolates the effect of who visited the training states much better than comparing the first and last points above.

<!-- present -->

## What a motion clip labels

At takeoff a G1 clip supplies a desired body pose and velocity. Many joint torque histories could lead toward that pose, with different contact forces. To collect DAgger action labels, query a controller at the learner's visited state and record its action in the same units the learner emits. P05's tracking solver illustrates the missing step between reference poses and action supervision.

<!-- end present -->
