<!-- present -->

## Learning an input rule from demonstrations

Behavior cloning fits a policy to expert state-action pairs:
$$\min_\theta \frac1N\sum_i\|\pi_\theta(o_i)-u_i^{\rm expert}\|^2.$$
The observation $o_i$ must contain only information available when the learned policy runs. If an expert uses exact simulator state but a student sees noisy sensors, imitation may be intrinsically ambiguous. Include observation normalization fitted on training data only.

<!-- end present -->

The first baseline should be deliberately simple. A linear policy on a low-dimensional system reveals the data pipeline without conflating representation learning, optimization, and control. More expressive policies are justified when the expert action map cannot be represented adequately.


<details class="derivation">
<summary>What action does squared-error imitation learn?</summary>

Hold an observation $o$ fixed and let $\mu=\mathbb E[u_E\mid o]$. For a predicted action $a$, write $u_E=\mu+(u_E-\mu)$. The conditional mean of the second term is zero, so
$$\mathbb E[\|a-u_E\|^2\mid o]=\|a-\mu\|^2+\mathbb E[\|u_E-\mu\|^2\mid o].$$
The minimizing action is the conditional mean. If the expert turns left or right around an obstacle with equal probability, a mean action can point straight ahead. A history of observations can resolve missing velocity or intent. A conditional action distribution can represent several choices when ambiguity persists. MIT's visuomotor lecture discusses how observation and action representations shape the imitation problem. [@mit-visuomotor]

</details>

<!-- present -->

## Demonstration collection

The loss averages over the examples we collect, so the choice of demonstrations determines which errors training can see. Run the expert from diverse initial conditions with a fixed controller rate and actuator limits. Save complete episodes with their initial state, observations, actions, and termination reason. Split by episode and initial-condition regime. A random row split leaks almost identical neighboring states between training and test sets.

<!-- end present -->

Fit on expert actions after the same clipping used during execution. If you instead train on unreachable requested actions, the optimization target and deployed controller differ.

<!-- present -->

## Worked distribution-shift example

Imagine an expert balancing a system near zero. Its dataset contains almost no states with a large angle. A small prediction error moves the student outside that region; the next observation is less familiar, producing another error. A low average action error on held-out expert trajectories can coexist with rapid closed-loop failure.

<!-- end present -->

For a linear expert $u=-Kx$ and a linear student, sufficiently rich noiseless training states can recover the expert exactly. This is a useful pipeline test. It does not demonstrate that behavior cloning is immune to distribution shift on nonlinear tasks. Our practice deliberately limits the student feature set and training coverage so the evaluation protocol remains important.

### What can a policy infer from a still image?

Use the P06 double integrator. At the center of the track the expert law is $u_E=\operatorname{clip}(-2p-1.5v,-1.5,1.5)$. Imagine recording a single camera frame each time the cart reaches $p=0$. Two identical images can now have different labels. When $v=+0.6$ m/s, the expert brakes with $-0.9$ m/s². When $v=-0.6$ m/s, the expert requests $+0.9$ m/s². A larger network receiving the same single image still has to predict one action for both events.

<!-- present -->

## Evaluation before more training

To detect the drift in the example above, let the learner choose several actions in succession and measure where it ends up. Report action prediction error on held-out demonstrations separately from rollout return, success rate, constraint violations, and expert-query count. Evaluate nominal and perturbed starts. Repeat training with several seeds when the fitting procedure or dataset is stochastic.

<!-- end present -->

A learned policy trained in simulation may exploit unrealistic dynamics or observations. Testing mass variation and noise is useful evidence, but not proof of transfer to hardware.

<!-- present -->

### What disappears when the camera sees only position?

<figure class="lecture-figure"><img src="images/hidden-velocity.png" alt="Opposite velocities produce different expert actions at the same position. A second panel shows the action across the full position and velocity plane."><figcaption>At zero position the two expert actions have opposite signs. The dotted mean minimizes squared error for equally frequent examples. Adding velocity separates the examples.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** At zero position, what should an equally weighted squared-error learner output? The two labels cancel. Ask for the missing measurement that would allow the policy to brake in both directions.

<!-- end discuss -->

To see what supervised learning does, fit a constant $a$ to those two labels. The mean squared loss is $[(a-0.9)^2+(a+0.9)^2]/2=a^2+0.81$. The minimizing action is zero, so the car coasts past the center. A speed sensor or a short history of time-stamped positions gives the policy a way to distinguish the two events. A second remedy is to include the operator's command when the demonstrations mix different goals. Both choices change the information available to the policy. The MIT visuomotor lecture gives a manipulation example of how observation and action representation enter a learned controller. [@mit-visuomotor]

<!-- present -->

### Build one supervised example

At controller tick $k$, save the observation available just before issuing the action, the expert command at that tick, and the episode identifier. If the expert outputs desired joint angles in radians, the regression labels are joint angles. Keep the servo gains and action hold time with the dataset so the same predictions produce comparable motion at evaluation.

<!-- end present -->

**Practice question.** Train once with $(p,v)$ and once after suppressing $v$. Compare errors separately for approaches from the left and right. Then give the full-state policy wider initial conditions. The first comparison probes missing information. The second probes coverage of the training distribution. These failure modes lead to different fixes, even when both appear as poor rollout tracking. [Open the imitation notebook](../../practices/p06-imitation/imitation.ipynb).

<!-- present -->

## Practice and exercise

Practice 6 trains a small polynomial policy to imitate a saturated feedback expert. It then compares expert-distribution test error with closed-loop costs on broader initial conditions. The next lecture adds expert labels on student-visited states.

<!-- end present -->

**Question:** Should a policy with lower validation MSE always have lower rollout cost? **Answer:** no. The errors may occur at different states, and some states are far more consequential to the future trajectory. Closed-loop evaluation measures the effects that the supervised objective only approximates.

The manipulation course provides context for imitation in richer robotic settings [@mit-manipulation]. The present practice isolates the control and dataset issues before introducing image encoders or large networks.
