<!-- present -->

## The control problem as an MDP

A Markov decision process specifies state, action, transition, reward, and termination. A policy maximizes expected discounted return,
$$J(\pi)=\mathbb E_\pi\left[\sum_{k=0}^{T-1}\gamma^kr_k\right].$$
This is still a feedback-control problem. The learning algorithm changes how the policy is obtained and what model information it requires.

<!-- end present -->

A reward $r=-\ell$ turns a cost into a learning objective, but its meaning depends on timestep and discount. If $\ell$ is a continuous cost rate, use approximately $r_k=-\Delta t\,\ell_k$ when comparing different update rates. Otherwise changing simulation frequency also changes the optimization objective.

<!-- present -->

## Bellman backup

How can a reward received several steps from now affect today’s choice? Assign a value to taking an action now and acting well afterward. For a tabular action-value estimate,
$$Q(s,a)\leftarrow Q(s,a)+\alpha\left[r+
\gamma\max_{a'}Q(s',a')-Q(s,a)\right].$$
At a true terminal state, omit the bootstrap term. A training time limit is different: if the underlying task continues and time is not part of the state, treating truncation as terminal biases the value target. A finite-horizon task can instead include remaining time in its state.

<!-- end present -->

The practice uses a deliberately small finite-state regulation problem. Q-learning can then be implemented and inspected directly, without a neural network or an unverified claim of learning robot locomotion.

<!-- present -->

## Worked update

Take $Q(s,a)=2$, reward $r=-1$, $\gamma=0.9$, maximum next value 3, and learning rate $\alpha=0.2$. The target is $-1+0.9(3)=1.7$. The new estimate is $2+0.2(1.7-2)=1.94$. For a terminal transition the target is instead $-1$, giving 1.4.

<!-- end present -->

This difference is large enough to affect behavior near resets. Unit-test terminal transitions before interpreting a reward curve.

<details class="derivation">
<summary>Why does a critic give an advantage estimate?</summary>

For a discounted return $G_t=r_t+\gamma G_{t+1}$, condition on the current state and action. Following policy $\pi$ afterward gives $Q^\pi(s,a)=\mathbb E[r_t+\gamma V^\pi(s_{t+1})\mid s,a]$. Subtract $V^\pi(s)$:
$$
A^\pi(s,a)=\mathbb E[r_t+\gamma V^\pi(s_{t+1})-V^\pi(s)\mid s,a].
$$
A one-step sample uses the measured reward and the critic's prediction at both states. At a true terminal state the continuation value is zero. A positive advantage means the sampled action led to a better return than the policy normally gets from that observation, assuming the observation carries enough state information. PPO can also combine several steps to estimate this quantity.

</details>

<!-- present -->

## Exploration and evaluation

An epsilon-greedy policy explores during training. Evaluation freezes the policy and disables exploratory action noise unless robustness to that noise is explicitly being tested. Keep independent random generators for training and final evaluation. Compare with a hand-designed controller and a random policy under the same task definition.

<!-- end present -->

Report success, state error, constraint violations, environment transitions, and wall time. A high return can reflect a poorly specified reward. For example, a robot rewarded only for staying alive may stand still when the intended task is locomotion.

<!-- present -->

## From tabular decisions to continuous actions

The tabular update can enumerate the next actions to find the largest value. With continuously variable joint commands, that enumeration is no longer available. Continuous state and action spaces motivate function approximation, actor-critic methods, and policy-gradient methods. Batched simulation accelerates data collection, but does not resolve observation design or sim-to-real mismatch. These are extension topics, not capabilities claimed by the tabular baseline.

<!-- end present -->

**Exercise:** Add a reward bonus for moving quickly and inspect whether the policy overshoots its target. Explain the outcome using the objective, rather than calling it a training bug. The CMU and MIT sources provide the next level of optimal-control and learning context [@cmu-control] [@mit-underactuated].


<details class="derivation">
<summary>Why does a policy gradient weight actions by advantage?</summary>

For trajectories drawn under $\pi_\theta$, the log probability is a sum of policy, initial-state and transition log probabilities. If the environment is independent of $\theta$, only the policy terms contribute to its derivative. The likelihood-ratio identity weights each $\nabla_\theta\log\pi_\theta(a_t|s_t)$ by its subsequent return. A state-only baseline contributes zero in expectation because $\sum_a\nabla_\theta\pi_\theta(a|s)=0$. For the discounted start-state objective this gives
$$\nabla_\theta J=\mathbb E\!\left[\sum_t\gamma^t\nabla_\theta\log\pi_\theta(a_t|s_t)\,A^\pi(s_t,a_t)\right].$$
For continuous actions replace the sum over actions by an integral. The actor changes action probabilities, and the critic estimates how much the choice improved on the state baseline. PPO uses data from a previous policy and limits the surrogate incentive for large probability changes. [@mit-manipulation-rl] [@ppo-paper]

</details>

<!-- present -->

### Why PPO clips different sides for good and bad actions

<figure class="lecture-figure"><img src="images/ppo-update.png" alt="Sample objective versus new to old density ratio for positive and negative advantage with a 0.2 clip range."><figcaption>For positive advantage the incentive flattens above 1.2. For negative advantage it flattens below 0.8. The shaded band marks the illustrative clipping interval.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** For a bad sampled action, which direction of probability change does clipping stop rewarding? Trace the negative-advantage panel toward smaller ratios. Below 0.8 the sample gives no extra incentive to decrease its probability further.

<!-- end discuss -->

For the same sampled action and observation, let $r$ be the new policy's probability density divided by the old density. The clipped objective uses the smaller of $rA$ and $\operatorname{clip}(r,1-\epsilon,1+\epsilon)A$. With $A=+1$, $r=1.4$ and $\epsilon=0.2$, the contribution is 1.2. With $A=-1$ and the same ratio it is $-1.4$. Raising the probability of an action that performed poorly therefore still incurs the full penalty. Clipping shapes the training objective. Actuator limits enter later when the learned controller runs. Read the clipped objective in Schulman et al., then inspect the box flip-up exercise in MIT's manipulation chapter for a second robot task. [@ppo-paper] [@mit-manipulation-rl]

<!-- present -->

## Application: learn to track velocity commands

The joystick supplies forward speed, lateral speed and yaw rate. PPO samples actions, scores their advantages over the critic prediction, and clips the probability-ratio objective to limit the incentive for a large policy change. During evaluation the actor uses its mean action. Each output offsets a nominal joint angle; a faster PD loop converts that angle into torque. Follow one turn command through the P07 traces. Compare steady yaw-rate error and transient lag, and repeat the command at lower friction [@go2-ppo].

<!-- end present -->

### How a reward becomes an actuator command

A tabular learner can index every state in the small P07 regulator. A Go2 policy instead represents a distribution over twelve joint commands. During training, a sampled action changes contact timing, which changes the velocities observed on later ticks. Give the actor credit by comparing the sampled outcome with what the critic expected at that state. A positive estimated advantage means the sampled action did better than that baseline. To make this concrete, with immediate reward 0.2, discount 0.99, a next-state value of 2 and a current estimate of 1.9, the one-step advantage estimate is $0.2+0.99(2)-1.9=0.28$. Longer estimates average information over several transitions.

<!-- present -->

### Trace one Go2 control tick

The command supplies three numbers: forward velocity, lateral velocity and yaw rate. Body sensors, joint configuration and velocity, the previous action, and gait phase complete the 50-entry observation. The exported actor returns 12 offsets. The joint target is the standing pose plus half the offset. The servos hold that target over five MuJoCo physics steps.

<!-- end present -->

At evaluation, a change in commanded forward velocity is immediate; acceleration of the body takes time and ground contact. Watch the first few tenths of a second after a command change in the browser. In P07, repeat one command schedule with two friction settings and the same reset seed. Report the time to attain the commanded velocity, any sustained tracking bias, and whether the robot stayed upright. Reward during training and these physical outcomes answer complementary questions. [Open the learning notebook](../../practices/p07-reinforcement-learning/learning.ipynb).

<!-- present -->

## What the trained Go2 follows

<figure class="lecture-figure"><img src="images/joystick.png" alt="Held-out reset 41. Commands and measured forward, lateral and yaw velocities share a time axis."><figcaption>Held-out reset 41. Commands and measured forward, lateral and yaw velocities share a time axis.</figcaption></figure>

<!-- end present -->
<!-- present -->

## Drive Go2

Set a forward command and watch the policy track it. Repeat the same command with a pull on the base and compare recovery time. [Open the Go2 policy lab](../../experiments/control/?task=go2).

<!-- end present -->

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Drive Go2" src="../../experiments/control/?task=go2&amp;embed=1"></iframe>
