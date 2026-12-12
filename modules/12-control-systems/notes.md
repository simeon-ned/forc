<!-- present -->

## A complete robot controller

A useful robot-control system usually contains more than one algorithm. A planner selects a task or reference, an estimator reconstructs the state, a feedback controller tracks the reference, and an actuator interface enforces the hardware contract. Learned policies can replace or assist individual layers. The interfaces must still specify units, frames, update rates, and failure behavior.

<!-- end present -->

<!-- present -->

## Worked interface audit

Fill the [controller card](../../site/content/controller-card.md) for one command before comparing algorithms. For the walking policy in lecture 11:

- **Observation:** joint encoders, body angular velocity, the previous action, and the velocity command.
- **Action and units:** joint-position targets, in radians.
- **Rates:** the policy updates at 50 Hz. The plant and the PD servo update at 1 kHz.
- **Not allowed:** simulator contact forces and the true friction coefficient. The deployed policy does not read them.
- **Expected failure:** evaluating the PD servo only at 50 Hz changes the sampled plant. The policy weights can be identical while the behavior changes.

To follow one command through the stack, count how often each component reads it. A policy trained at 50 Hz emits joint targets. The simulator runs at 1 kHz and a PD servo evaluates every physics step. Deploying the policy at 50 Hz while evaluating PD only at that same rate changes the control system. The policy weights can be identical while behavior changes substantially.

<!-- end present -->

The same audit applies to observation filtering, frame conventions, torque clipping, and delayed measurements. Record the full loop rather than only the policy network.


<details class="derivation">
<summary>Why does the inner-loop update rate affect the outer controller?</summary>

Linearize a plant and its inner feedback loop at the fast period: $x_{j+1}=A_i x_j+B_i r$. Hold the outer command $r$ fixed over $m$ inner ticks. Repeated substitution gives
$$x_{j+m}=A_i^m x_j+\left(\sum_{k=0}^{m-1}A_i^k B_i\right)r.$$
For two ticks the input coefficient is $A_iB_i+B_i$. Replacing both ticks with one slow servo changes this sampled plant. Use the deployed inner-loop period to evaluate the outer controller. Lynch and Park chapter 11 develops the distinction between motion commands and actuator inputs. [@lynch-park]

</details>

<!-- present -->

## Project experiment

Choose a bounded task: cart-pole recovery, constrained flight, arm tracking with payload changes, or a contact-rich manipulation problem. Declare one main question, a baseline, a candidate improvement, and measurable success criteria. Keep the first evaluation suite small enough to run reliably on a CPU.

<!-- end present -->

Use paired initial conditions across methods. Include nominal and deliberately perturbed cases, at least one ablation, and a failure analysis. Report every tested seed and failed episode. A video is supporting evidence; the configuration, code, and numerical results establish reproducibility.

<!-- present -->

## Limits of the claims

A simulation comparison can show improved performance on the chosen test distribution. It cannot alone establish hardware safety, global stability, or superiority across robots. Explain model simplifications and the operating region. For contact tasks, vary friction and solver settings separately from controller gains.

<!-- end present -->

The requested MIT material provides richer underactuated and manipulation examples, while native MuJoCo batching offers a path to larger CPU simulation batches [@mit-underactuated] [@mit-manipulation] [@mujoco-batch].

<!-- present -->

## Which conclusion does the experiment support?

Which part of your system uses a model, which part uses data, and which part handles constraints? A strong project answers this precisely, explains the observed tradeoffs, and leaves a reusable experiment that someone else can run. The project practice supplies a report checklist and reproducibility command rather than a pre-solved research result.

<!-- end present -->



<!-- present -->

## Application: compare two locomotion controllers

Consider a floating-base robot tracking a commanded forward speed. A model-based stack may plan center-of-mass motion and foot placement, then solve for feasible contact forces and joint torques. A learned policy may map proprioception and commands to joint targets, with lower-level PD control producing torque.

<!-- end present -->

These systems expose different action spaces. Comparing a learned joint-target policy with a torque controller requires including the lower-level actuator dynamics and PD gains. Equal policy rates do not imply equal closed-loop bandwidth.

For legged robots, contact changes the feasible forces and dynamics. During flight, the base cannot produce arbitrary translational acceleration through internal joint torques. During stance, ground reaction forces provide additional authority, subject to friction and unilateral contact. A policy that ignores the contact mode can request physically impossible motion.

<!-- present -->

## A common push-recovery test

Forward-speed tracking shows how each controller follows a command. A lateral push tests a different choice: how the controller uses its support feet to recover. Choose a lateral push with a declared impulse and phase. Log the COM, stance feet, actuator commands, and recovery time. For a model-based controller inspect the next pressure-center command and support limits. For a learned controller inspect the observation and commanded joint targets. In the reduced G1 balance exercise both policies see the same state and act through the same support interval. For the full Go2 actor record falls as well as tracking error. A rollout that terminates early has a different evaluation duration.

<!-- end present -->

### Read a paired push experiment

Take the G1 in the P08 experiment and apply a lateral 60 N load for 0.1 s at the pelvis. The imposed impulse is 6 N s. Integrating the horizontal momentum equation over the same interval gives a change due to **both** that impulse and the horizontal ground-reaction impulse. In stance, using $6/m$ alone to predict the measured COM velocity change omits the feet. During flight the same calculation would be much closer if other horizontal external forces were negligible.

<!-- present -->

### A lateral push and a delayed fall

<figure class="lecture-figure"><img src="images/push-recovery.png" alt="Lateral COM displacement and pelvis height for the full G1 with fixed-support MPC and with the stepping policy."><figcaption>Shading marks the applied push. The fixed-support trace ends at the 0.45 m pelvis cutoff at 4.50 s. The stepping policy completes the 6 s recording.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** Would a comparison limited to the first three seconds detect the eventual failure? Keep reading through the pelvis-height cutoff. Distinguish equal applied impulses from equal control authority after the impulse.

<!-- end discuss -->

The large drop in height occurs several seconds after the external force ends. That timing matters. Calling the difference an immediate impact effect would miss the subsequent support and posture dynamics. First read the lateral COM response during the shaded interval. Then inspect the feet in the replay when the two height traces diverge. The fixed-support controller can shift pressure through the ankles. The learned controller can also change leg targets and step. This experiment compares two complete controllers with different available recovery strategies. It does not isolate a benefit attributable to the training algorithm alone.

<!-- present -->

### Choose the next experiment from the claim

To test sensitivity to push size, vary impulse at a fixed onset time. To test sensitivity to contact phase, hold the force waveform fixed and vary the onset. For each pair record completion time, minimum pelvis height and final lateral speed. Score controllers on the same reset states and use the same fall criterion.

<!-- end present -->

A single RMS tracking number can conceal a fall if the failed trajectory is averaged over a shorter time. Report time to failure alongside RMS over a declared common interval or a separately defined failure cost. For an ablation, compare the fixed-support controller with a version that may relocate a foot while retaining the same estimator and torque limits. For a second task, run the Go2 command schedule and ask whether a low-friction turn fails through the same mechanism. The G1 impulse result itself says nothing about that command-conditioned gait. Tedrake's legged-robot chapter develops the relation between pressure, momentum and contact placement behind these questions. [@mit-legged]

<!-- present -->

## Compare G1 controllers

Compare the fixed-support MPC and stepping policy recordings under the same push. Watch the lateral center of mass and the feet together. [Open the G1 comparison](../../experiments/control/?task=balance).

<!-- end present -->

Hold Ctrl and right-drag during playback to start a live MuJoCo run from that frame. The browser replays the saved actuator commands after your push. Compare its response with the original recording on the next loop. This tests sensitivity to a disturbance while holding the command sequence fixed.

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Compare G1 controllers" src="../../experiments/control/?task=balance&amp;embed=1"></iframe>

<details class="application-detail">
<summary>Which G1 model and controller produced each recording?</summary>

P05 tracks a supplied flip on a reduced G1 with receding-horizon iLQR. P08 uses a pretrained Unitree 12-action leg policy on the 29-actuator Menagerie G1. The upper-body position servos hold the home pose in both runs. The leg policy is tested alongside a fixed-support predictive balance controller on that same model. Both receive a 60 N lateral pelvis force for 0.1 seconds at time 2.0 s. The policy updates joint targets at 50 Hz. The joint PD controller applies torques at 500 Hz. Look at COM motion, loss of support and duration before interpreting an RMS error. One paired push is an illustration; vary the impulse and starting gait phase to study recovery.

</details>
