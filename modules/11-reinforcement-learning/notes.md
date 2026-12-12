<!-- present -->

## What would count as learning to walk?

<figure class="lecture-figure"><video controls playsinline preload="metadata" width="640" style="display:block;max-width:100%;height:auto;margin:auto" aria-label="Parallel simulated quadrupeds walking" src="images/quadruped/output_h264.mp4"></video><figcaption>Watch one robot through several footfalls. What would you need to measure to tell whether it obeyed the operator? Simulation footage by Federico Sarrocco and Leonardo Bertelli. <a href="images/quadruped/output_h264.mp4">Open the video</a>.</figcaption></figure>

<!-- end present -->

The robots in the film can all move while making different tracking errors. To judge a turn, we need the requested yaw rate, the measured yaw rate, and the time between them. We will build up to that measurement from a single Bellman update and finish by driving the course Go2. The walkthrough, four diagrams, policy animation, and opening film come from Federico Sarrocco and Leonardo Bertelli. Their companion repository contains the environment and training code. [@quadruped-walk] [@argo-locomotion]

<!-- present -->

## What makes a control problem a Markov decision process?

At tick $t$, the robot is in state $s_t$. Its **policy** chooses an action $a_t$. The environment advances to $s_{t+1}$ and assigns a scalar **reward** $r_t$ to that transition. The **Markov property** says that once we know the current state and action, earlier history gives no extra information about the distribution of the next state and reward.

A walking robot can have the same joint angles just before a foot lands and just after it lifts. The same motor command can produce different motion in those two situations. Which measurements would help you predict what happens next?

<!-- end present -->

We write an MDP as $(\mathcal S,\mathcal A,P,R,\gamma)$. The first two entries give the possible states and actions. The transition model $P(s'\mid s,a)$ describes where an action can take the robot. The reward rule $R(s,a,s')$ scores the transition, and the discount $\gamma$ sets the weight of later rewards. For an episodic task we also specify how the initial state is drawn and what ends the episode. A deterministic policy chooses one action per state. A stochastic policy $\pi(a\mid s)$ gives a distribution over actions.

### A walking robot following a speed command

The operator selects a forward speed. At each tick the policy sends target angles to the leg joints. The servos and the forces at the feet determine how the robot moves before the next tick. A reward can score the difference between requested and measured speed and charge for abrupt changes in the targets.

The **state** includes what determines the next transition, such as body pose and velocity, joint angles and velocities, and the current command. The **observation** $o_t$ is what the controller can actually read, such as a gyroscope measurement, joint encoder readings, and the requested speed. Floor friction can affect the transition even when the robot has no sensor for it. We write $\pi(a\mid o)$ for a policy that acts on observations.

<!-- present -->

### Reward scores one step. Return scores the sequence.

Suppose the walking robot is moving too slowly. It can keep its current stride or lengthen the next one. Consider a simplified two-tick task with illustrative rewards for tracking error and effort. A longer stride costs more effort now and brings the robot up to speed on the next tick.

| First choice | Reward now | Reward next tick | Return with $\gamma=0.5$ |
| --- | ---: | ---: | ---: |
| Keep the stride | $-1$ | $-4$ | $-1+0.5(-4)=-3$ |
| Lengthen the stride | $-2$ | $0$ | $-2+0.5(0)=-2$ |

<!-- end present -->

Both rows start from the same state and follow the same policy after the first choice. The example ends after the second reward. The **return** $G_t$ is the discounted sum of rewards on one trajectory. More generally, for an episode ending at time $T$,
$$G_t=\sum_{k=0}^{T-t-1}\gamma^k r_{t+k}.$$
Training seeks a policy with high expected return from its starting states, $J(\pi)=\mathbb E_\pi[G_0]$.

A reward $r=-\ell$ turns a cost into a learning objective, but its meaning depends on timestep and discount. If $\ell$ is a continuous cost rate, use approximately $r_k=-\Delta t\,\ell_k$ when comparing different update rates. Otherwise changing simulation frequency also changes the optimization objective.

<!-- present -->

### Where the reward goes

<figure class="lecture-figure"><img src="images/quadruped/rl-framework.webp" alt="Observations and a sampled command enter the policy. Actions return to the simulated robots, and rewards go to the trainer."><figcaption>Follow the red arrow for one control tick. Follow the blue arrow to see where future policy updates get their evidence. Figure by Sarrocco and Bertelli.</figcaption></figure>

<!-- end present -->

Consider two copies of a robot with identical joint angles and velocities. One is asked to stop and the other to turn. A controller observing only the robot would see identical inputs. Include the command in the observation so the actor can choose different actions. The simulator also keeps quantities such as ground friction and contact forces. It can use those to advance the state or score a transition even when the actor cannot measure them.

<!-- present -->

## Value, action-value, and advantage

Fix a policy $\pi$ and a state $s$. Each quantity answers a different question about expected return.

| Quantity | Question |
| --- | --- |
| State value $V^\pi(s)=\mathbb E_\pi[G_t\mid s_t=s]$ | Starting here, how well will this policy do? |
| Action-value $Q^\pi(s,a)=\mathbb E_\pi[G_t\mid s_t=s,a_t=a]$ | What if I choose $a$ now and follow the policy afterward? |
| Advantage $A^\pi(s,a)=Q^\pi(s,a)-V^\pi(s)$ | How much does that first choice improve on the policy's usual return here? |

<!-- end present -->

For the Q-function, we can evaluate any available first action, including one the policy would never choose on its own. For discrete actions the policy's usual return is the weighted average $V^\pi(s)=\sum_a\pi(a\mid s)Q^\pi(s,a)$. Consequently, the advantages at a state average to zero when actions are drawn from that same policy.

<!-- present -->

### Can a negative reward give a positive advantage?

Return to the stride decision. Suppose the policy is equally likely to keep or lengthen the stride. The two returns above are deterministic in this example, so they also give the two Q-values. Before the robot chooses, its state value is their average.
$$V^\pi(s)=\tfrac12(-3)+\tfrac12(-2)=-2.5.$$
Lengthening the stride has advantage $-2-(-2.5)=+0.5$. Keeping the stride has advantage $-3-(-2.5)=-0.5$. The extra effort earns a negative reward on the first tick, yet the faster second tick makes the longer stride worth favoring.

<!-- end present -->

In a walking controller, the actor can change a knee target to adjust the stride. A **critic** estimates the return the walking policy usually achieves from that situation. An advantage estimate compares what followed the sampled target with that baseline. This gives the actor a signal about which targets to make more or less likely on future landings. [@mit-manipulation-rl]

<!-- present -->

## Bellman backup

How can a reward received several steps from now affect today’s choice? Assign a value to taking an action now and acting well afterward. Q-learning estimates the optimal action-value $Q^*(s,a)$. Its target uses the best estimated next action, which explains the maximum in the tabular update [@q-learning-paper].
$$Q(s,a)\leftarrow Q(s,a)+\alpha\left[r+
\gamma\max_{a'}Q(s',a')-Q(s,a)\right].$$
At a true terminal state, omit the bootstrap term. A training time limit is different: if the underlying task continues and time is not part of the state, treating truncation as terminal biases the value target. A finite-horizon task can instead include remaining time in its state.

<!-- end present -->

In a small discrete model, one table entry stores the estimate for each state and action. The learning rate $\alpha$ sets how far an observed transition moves its entry toward the target.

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
A one-step sample uses the measured reward and the critic's prediction at both states. At a true terminal state the continuation value is zero. Individual samples fluctuate with the next state and reward. With an exact value function, their conditional mean equals the advantage. PPO can also combine several steps to estimate this quantity.

</details>

<!-- present -->

## Exploration and evaluation

An epsilon-greedy policy explores during training. Evaluation freezes the policy and disables exploratory action noise unless robustness to that noise is explicitly being tested. Keep independent random generators for training and final evaluation. Compare with a hand-designed controller and a random policy under the same task definition.

<!-- end present -->

Report success, state error, constraint violations, environment transitions, and wall time. A high return can reflect a poorly specified reward. For example, a robot rewarded only for staying alive may stand still when the intended task is locomotion.

<!-- present -->

## From tabular decisions to continuous actions

The one-step backup above is the critic's target. With continuously variable joint commands, the actor cannot enumerate the next action. Practice 7 runs the resulting loop on a CPU batch of Go2 robots: one shared observation, one reward, a time limit that bootstraps, a fall that does not, and a single clipped update. A few updates show the loop. They are not the training run that produced the saved gait.

<!-- end present -->

**Exercise:** Add a reward bonus for moving quickly and inspect whether the policy overshoots its target. Explain the outcome using the objective, rather than calling it a training bug. The CMU and MIT sources provide the next level of optimal-control and learning context [@cmu-control] [@mit-underactuated].


<details class="derivation">
<summary>Why does a policy gradient weight actions by advantage?</summary>

For trajectories drawn under $\pi_\theta$, the log probability is a sum of policy, initial-state and transition log probabilities. If the environment is independent of $\theta$, only the policy terms contribute to its derivative. The likelihood-ratio identity weights each $\nabla_\theta\log\pi_\theta(a_t|s_t)$ by its subsequent return. A state-only baseline contributes zero in expectation because $\sum_a\nabla_\theta\pi_\theta(a|s)=0$. For the discounted start-state objective this gives
$$\nabla_\theta J=\mathbb E\!\left[\sum_t\gamma^t\nabla_\theta\log\pi_\theta(a_t|s_t)\,A^\pi(s_t,a_t)\right].$$
For continuous actions replace the sum over actions by an integral. The actor changes action probabilities, and the critic estimates how much the choice improved on the state baseline. PPO uses data from a previous policy and limits the surrogate incentive for large probability changes. [@mit-manipulation-rl] [@ppo-paper]

</details>

<!-- present -->

## From a joystick command to twelve joint targets

<figure class="lecture-figure"><img src="images/quadruped/policy.gif" alt="Animated network maps robot measurements and joystick references to target positions for the leg joints."><figcaption>Pick a single output, such as a knee target. Its value can depend on the command and on measurements from all four legs. Animation by Sarrocco and Bertelli.</figcaption></figure>

<!-- end present -->

In the walkthrough, each leg has three actuated joints. The actor proposes twelve angle changes about a standing pose. In the course lab a dimensionless actor output $a_i$ sets $q_i^*=q_{i,0}+0.5a_i$ in radians. A knee with nominal angle $-1.8$ rad and output $+0.4$ therefore receives a target of $-1.6$ rad. Its position servo responds to the error at the current joint angle. The resulting ground force also depends on whether the foot is in contact.

<!-- present -->

### What can the actor observe?

| Input at one policy tick | Walkthrough design | Course Go2 checkpoint |
| --- | --- | --- |
| Body motion | Linear and angular velocity (6) | Linear and angular velocity (6) |
| Attitude | Roll and pitch (2) | Components of the up direction (3) |
| Joint feedback | Angles and rates (24) | Angles relative to standing pose and rates (24) |
| Action history | Previous action (12) | Previous action (12) |
| Operator command | Forward speed, lateral speed, yaw rate, height (4) | Forward speed, lateral speed, yaw rate (3) |
| Gait clock | None | Sine and cosine of phase (2) |
| Total | **48** | **50** |

<!-- end present -->

When reading a saved policy, check the order, units, frames and scaling of the inputs as well as their count. A swapped forward and lateral command still gives a 50-entry vector. Test those axes independently in the lab. [@quadruped-walk] [@go2-ppo]

<!-- present -->

### Scoring one step

A tracking bonus can decay with squared speed error. For a forward command of 0.6 m/s and a measured speed of 0.3 m/s, a tracking width of 0.3 m/s gives $\exp[-(0.3/0.3)^2]\approx0.37$. At the commanded speed the bonus reaches 1. Would a robot earn the same total reward if its body bounced on every step?

<!-- end present -->
<!-- discuss -->

**Discuss.** Two rollouts track the same planar velocity and yaw rate. Use the other five terms to compare them. Which robot maintains the requested height and stays level? Which bounces less, stays closer to its standing pose, and asks for smaller changes in joint targets?

<!-- end discuss -->

Use separate scales for planar velocity and yaw rate so each error is measured in units appropriate to its command. The table gives one way to assemble the walkthrough's objective. Add bonuses and subtract penalties with positive weights. Choose scales and weights for the task.

| Quantity | Per-step term | What to look for in a rollout |
| --- | --- | --- |
| Planar tracking | $\exp(-\lVert v_{xy}-v^*_{xy}\rVert^2/\sigma_v^2)$ | Sideways drift during a forward command |
| Turning | $\exp(-((\omega_z-\omega^*_z)/\sigma_\omega)^2)$ | Lag after reversing the requested turn |
| Height | $(z-z^*)^2$ | Persistent crouch at the requested speed |
| Pose | $\lVert q-q_0\rVert^2$ | Joint excursions far from the standing pose |
| Action changes | $\lVert a_t-a_{t-1}\rVert^2$ | Alternating targets across successive ticks |
| Vertical speed | $v_z^2$ | A bouncing trunk even at the correct mean height |
| Tilt | $\mathrm{roll}^2+\mathrm{pitch}^2$ | A trunk that leans persistently |

A large penalty on action changes can make the robot smooth yet late on a reversal. Plot both the tracking error and action increments before changing its weight. The course trainer also scores swing-foot clearance and stance contact against a gait clock. This gives it an explicit timing preference when several gaits could track the same joystick command.

<!-- present -->

### Falling, timing out and starting again

For a height-and-tilt task, terminate when the base drops below the minimum height or either tilt magnitude exceeds its limit. A healthy robot reaching a data-collection time limit gets a truncation. Which final observation should the critic use in each case?

<!-- end present -->

On a fall the Bellman target is the final reward. At a continuing-task timeout, add the discounted value at the last observation **before reset**. Reading the new standing observation here would give the timeout transition the value of a fresh start, even if the robot was still moving. At reset, sample small joint-angle and joint-rate perturbations about the nominal state, initialize the previous action, and draw a command. Measure base height from the simulator pose or an estimator. In the walkthrough's listed observation order the third entry is vertical *velocity*. The course trainer uses its own fall test based on the vertical component of the up direction.

<!-- present -->

## How PPO trains the walking policy

Freeze the current actor and sample 24 decisions in each of 256 Go2 simulations. That gives 6,144 transitions for an update. Save each sampled action, its old log probability, its reward, and the critic's value estimate. Use the subsequent rewards and values to estimate an advantage for each decision.

<!-- end present -->

Shuffle this batch into minibatches. Fit the critic to its return targets and update the actor with the clipped objective below. The course trainer uses five passes through the batch, then collects fresh rollouts with the updated actor. At evaluation the course uses the actor mean so repeated commands can be compared under controlled resets. [@ppo-paper]

<!-- present -->

### Why PPO clips different sides for good and bad actions

<figure class="lecture-figure"><img src="images/ppo-update.png" alt="Sample objective versus new to old density ratio for positive and negative advantage with a 0.2 clip range."><figcaption>For positive advantage the incentive flattens above 1.2. For negative advantage it flattens below 0.8. The shaded band marks the illustrative clipping interval.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** For a bad sampled action, which direction of probability change does clipping stop rewarding? Trace the negative-advantage panel toward smaller ratios. Below 0.8 the sample gives no extra incentive to decrease its probability further.

<!-- end discuss -->

For the same sampled action and observation, let $r$ be the new policy's probability density divided by the old density. The clipped objective uses the smaller of $rA$ and $\operatorname{clip}(r,1-\epsilon,1+\epsilon)A$. With $A=+1$, $r=1.4$ and $\epsilon=0.2$, the contribution is 1.2. With $A=-1$ and the same ratio it is $-1.4$. Raising the probability of an action that performed poorly therefore still incurs the full penalty. Clipping shapes the training objective. Actuator limits enter later when the learned controller runs. [@ppo-paper] [@mit-manipulation-rl]

<!-- present -->

## Evaluate a trained walking policy

Command a turn from rest. Compare the first yaw-rate peak with the requested rate, then measure the remaining error after the transient. Repeat the command at lower friction with the same reset seed. The two traces expose when the policy loses tracking and whether it can recover. [@go2-ppo]

<!-- end present -->

### How a reward becomes an actuator command

The Go2 walking policy represents a distribution over twelve joint commands. During training, a sampled action changes contact timing, which changes the velocities observed on later ticks. Give the actor credit by comparing the sampled outcome with what the critic expected at that state. A positive estimated advantage means the sampled action did better than that baseline. To make this concrete, with immediate reward 0.2, discount 0.99, a next-state value of 2 and a current estimate of 1.9, the one-step advantage estimate is $0.2+0.99(2)-1.9=0.28$. Longer estimates average information over several transitions.

<!-- present -->

### Trace one Go2 control tick

The command supplies three numbers: forward velocity, lateral velocity and yaw rate. Body sensors, joint configuration and velocity, the previous action, and gait phase complete the 50-entry observation. The exported actor returns 12 offsets. The joint target is the standing pose plus half the offset. The servos hold that target over five MuJoCo physics steps.

<!-- end present -->

At evaluation, a change in commanded forward velocity is immediate; acceleration of the body takes time and ground contact. Watch the first few tenths of a second after a command change in the browser. To test sensitivity to friction, repeat the same command schedule on two surfaces from the same initial state. Report the time to attain the commanded velocity, any sustained tracking bias, and whether the robot stayed upright. Reward during training and these physical outcomes answer complementary questions.

<!-- present -->

## What the trained Go2 follows

<figure class="lecture-figure"><img src="images/joystick.png" alt="Held-out reset 41. Commands and measured forward, lateral and yaw velocities share a time axis."><figcaption>Held-out reset 41. Commands and measured forward, lateral and yaw velocities share a time axis.</figcaption></figure>

<!-- end present -->
<!-- present -->

## Drive Go2

Set a forward command and watch the policy track it. Repeat the same command with a pull on the base and compare recovery time. [Open the Go2 policy lab](../../experiments/control/?task=go2).

<!-- end present -->

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Drive Go2" src="../../experiments/control/?task=go2&amp;embed=1"></iframe>

## Further reading

The 90-minute class stops after driving Go2. The notes below cover domain randomization, history adaptation, and other locomotion stacks.

### What changes on a different floor?

<figure class="lecture-figure"><img src="images/quadruped/domain-randomization.webp" alt="Floor friction, delay, sensor noise and pushes vary across simulated training episodes."><figcaption>Which quantities should stay fixed for a whole rollout? Which should fluctuate from one measurement to the next? Figure by Sarrocco and Bertelli.</figcaption></figure>

Imagine a foot slipping during the first turn on a polished floor. Varying initial joint angles gives the actor practice recovering from a poor starting pose. Varying the friction coefficient changes the forces the foot can transmit throughout the trial. For a payload experiment, draw one mass and inertia at reset and keep them for the episode. For a noisy IMU, draw a bias at reset and add measurement noise at each tick. To model latency, delay the command actually applied to the servo. To test recovery, apply a finite push partway through a rollout. Compare the same command sequence across held-out conditions and record the fall rate and speed error. Tan et al. study how actuator modeling, latency and variation in simulation affect transfer to a physical quadruped. [@tan-quadruped]

### Learning what recent motion reveals

<figure class="lecture-figure"><img src="images/quadruped/domain-adaptation-training.webp" alt="In phase one an encoder describes simulated dynamics to the policy. In phase two an adaptation module learns to predict that description from recent motion."><figcaption>The simulator knows the payload and terrain. Phase one teaches the actor how to use this information. Phase two supplies a target for an estimator that sees only the robot's history. Figure by Sarrocco and Bertelli.</figcaption></figure>

In Rapid Motor Adaptation, sample environment parameters $\mu$ and learn an encoder $z=e(\mu)$ together with a policy conditioned on $z$. Then hold that encoder and base policy fixed. Use histories $h_t$ of observations and applied actions to train an estimator $\phi$ by minimizing $\lVert\phi(h_t)-e(\mu)\rVert^2$. A history can reveal that a planted foot keeps slipping after a sideways command. The target is a representation useful for control, so several physical conditions can share a similar encoding. [@rma-legged]

### Running the adapted policy on a robot

<figure class="lecture-figure"><img src="images/quadruped/domain-adaptation-deployment.webp" alt="Recent states and actions feed an adaptation module whose estimated latent and the latest observation feed the base policy on the robot."><figcaption>The estimator updates its description of the terrain from recent motion. The actuator loop can keep using the latest estimate between updates. Figure by Sarrocco and Bertelli.</figcaption></figure>

At deployment the actor uses $\pi(a_t\mid o_t,\hat z_t)$ with $\hat z_t=\phi(h_t)$. Immediately after the robot steps onto a new surface, most of its history still describes the old one. Measure the first few footfalls separately from steady walking to expose that delay. The course Go2 actor takes a single 50-entry observation. Its friction experiment tests how one frozen policy generalizes. The RMA paper reports a separate hardware experiment with an explicit adaptation module. [@rma-legged]

For two extensions from the walkthrough, Peng et al. use animal motion as a reference for the gait, and Kumar et al. fine-tune a bipedal base policy with the estimates it will receive on hardware. [Learning locomotion from animals](https://arxiv.org/abs/2004.00784) · [Adapting RMA to bipeds](https://arxiv.org/abs/2205.15299).

### Humanoid locomotion resources

- See the joints and range of motion of the humanoid used in the resources below. [Unitree G1 hardware](https://www.unitree.com/g1/)
- Inspect how mjlab configures velocity tracking for G1, including joint actions and foot contacts. [mjlab G1 task configuration](https://github.com/mujocolab/mjlab/blob/main/src/mjlab/tasks/velocity/config/g1/env_cfgs.py)
- Follow a G1 policy through a simulation step in the Newton physics engine. [Newton G1 example](https://github.com/newton-physics/newton/blob/main/newton/examples/robot/example_robot_g1.py)
- Find the flat- and rough-terrain G1 velocity-tracking tasks in the Isaac Lab environment catalog. [Isaac Lab locomotion environments](https://isaac-sim.github.io/IsaacLab/v2.1.1/source/overview/environments.html#locomotion)

### Project demos and further viewing

- [SuperMimic — humanoid motion tracking](https://supermimic.github.io/)
- [Zero-shot embodied skill transfer for athletic robot control (video)](https://www.youtube.com/watch?v=3M6kFLc85EE)
- [Learning Quadrupedal Locomotion over Challenging Terrain](https://leggedrobotics.github.io/rl-blindloco/)
