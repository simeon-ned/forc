<!-- present -->

## The question a controller answers

A controller chooses an input using available information. A robot model predicts the consequences of that input. These are separate objects, even when a learning algorithm trains the controller inside a simulator. For a deterministic continuous model write $\dot x=f(x,u)$. A sampled implementation uses $x_{k+1}=F_{\Delta t}(x_k,u_k)$ with the input held between updates.

<!-- end present -->

For a mechanical system, a convenient physical state is $(q,v,a)$: configuration, generalized velocity, and optional actuator activation. MuJoCo calls the arrays qpos, qvel, and act. Sensors produce observations $y=g(x)$; a policy receiving $y$ cannot assume access to hidden ground-truth velocity. In our first practices we deliberately use full state, and label that assumption.

<!-- present -->

## Regulation versus tracking

Regulation brings the system to a fixed equilibrium $(x^\star,u^\star)$ satisfying $f(x^\star,u^\star)=0$. Tracking follows a time-varying feasible reference $(x^\star(t),u^\star(t))$. A constant zero input is not a universal equilibrium: a hovering vehicle needs thrust to balance gravity.

<!-- end present -->

Define a scalar performance measure before tuning gains. For position tracking, report RMS error in metres, peak error, control effort with units, saturation fraction, and failures. A weighted cost such as $\sum_k e_k^\top Qe_k+u_k^\top Ru_k$ is useful for optimization but does not replace those interpretable metrics. Changing units changes its numerical weights.

<!-- present -->

## PD as state feedback

Start with regulation: hold one joint at a fixed angle. Near the operating point, approximate the joint dynamics by $I\ddot q=u$. With $e=q-q^\star$ and $u=-k_pe-k_d\dot e$,
$$I\ddot e+k_d\dot e+k_pe=0.$$
The characteristic polynomial gives natural frequency $\omega_n=\sqrt{k_p/I}$ and damping ratio $\zeta=k_d/(2\sqrt{Ik_p})$. Positive gains stabilize this ideal continuous scalar system. A coupled robot, sampled controller, or delayed measurement requires additional analysis.

<!-- end present -->

The velocity term dissipates motion. The proportional term creates a restoring action. Increasing both gains can shorten the ideal response while demanding larger torques and making the implementation more sensitive to delay and noise.


<details class="derivation">
<summary>Choose feedback gains from a pair of poles</summary>

For an inertial coordinate with constant reference, divide the error equation by $I$. Match $s^2+(k_d/I)s+k_p/I$ with $s^2+2\zeta\omega_n s+\omega_n^2$. This sets $k_p=I\omega_n^2$ and $k_d=2\zeta I\omega_n$. The resulting poles are
$$s_{1,2}=-\zeta\omega_n\pm\omega_n\sqrt{\zeta^2-1}.$$
For $0<\zeta<1$, the real part sets the envelope decay and the imaginary part sets the oscillation frequency. This prediction assumes an instantaneous force input. Test a sampled or torque-limited implementation separately. See Spong, Hutchinson and Vidyasagar, *Independent Joint Control*, and Lynch and Park §11.4.1. [@spong] [@lynch-park]

</details>

<!-- present -->

## Controllability and pole placement

For a cart with state $(p,v)$ and a force input, $B=(0,1/m)^T$. One input changes acceleration immediately. Through the dynamics it also changes position, so the columns of $[B,AB]$ span both state directions. With feedback $u=-k_p p-k_d v$, select closed-loop poles by matching the polynomial $s^2+(k_d/m)s+k_p/m$. In P02, double the mass after selecting the poles and predict which measured response will change.

<!-- end present -->
<!-- present -->

## Worked gain choice

For $I=0.5$ kg m$^2$, $\omega_n=4$ rad/s and $\zeta=0.8$, choose $k_p=I\omega_n^2=8$ N m/rad and $k_d=2\zeta I\omega_n=3.2$ N m s/rad. A 1 rad initial error requests 8 N m even before including gravity. If the actuator limit is 3 N m, the intended second-order response is immediately unavailable.

<!-- end present -->

This calculation is a starting point for tuning, not a guarantee for the full robot. Inspect the actual coupled motion and saturation trace.

<!-- present -->

## Integral action

The gains above set the transient response. If a constant load also acts on the joint, PD control needs a position offset to produce a steady holding torque. To accumulate that persistent error, let $\dot z=e$ and $u_{\rm raw}=-k_pe-k_dv-k_iz$. A constant disturbance can be rejected at equilibrium because $z$ supplies the required steady force. But if the actuator clips while the error persists, $z$ keeps growing. Once the target becomes reachable, the accumulated integral can cause a large overshoot.

<!-- end present -->

A simple conditional-integration rule freezes the integral when saturation and the proposed integral update would drive the command farther outside the limit. Back-calculation is another option. State the sign convention and test it on both positive and negative saturation. Reset or deliberately preserve the integrator when resetting an episode; either choice changes the experiment.

<!-- present -->

## Worked example: a disturbed mass

Consider $m\ddot p=u+d$, with $m=2$ kg and a constant disturbance $d=1$ N. Under proportional control $u=-k_p(p-p^\star)$ with $k_p=20$ N/m, a stationary solution has error $d/k_p=0.05$ m. Adding velocity feedback damps oscillation, but does not remove this offset. Integral action or a correctly estimated feedforward disturbance can remove it, subject to actuator limits.

<!-- end present -->

An open-loop force computed from the nominal model cannot react to an unexpected disturbance. Feedback can react, but a noisy measurement or a delayed loop can also inject unwanted motion. We therefore evaluate perturbations, delay, and saturation explicitly.

<!-- present -->

## Exercise

For a unit mass, apply semi-implicit Euler with $k_p=100$, $k_d=0$, and $\Delta t=0.25$ s. Is positive stiffness enough to make the discrete trajectory stable?

<!-- end present -->

**Answer check:** the undamped symplectic Euler oscillator requires $\Delta t\sqrt{k_p/m}<2$ for bounded generic trajectories. Here the product is 2.5, so the sampled numerical system is unstable despite stable continuous oscillations. The modeling course derives this limitation.

The practice compares PD with bias-compensated control under the same torque limit. Use the failure cases to decide whether poor tracking comes from missing dynamics, insufficient actuation, or a timing problem.

<!-- present -->

## The experimental contract

Fix the model, initial-state distribution, controller update interval, physics timestep, termination rules, and evaluation seeds. Run a baseline with the same information and force limits. Split tuning trials from final evaluation trials. Save the configuration and software version with the output, so an attractive trajectory can be reproduced.

<!-- end present -->

<!-- present -->

## Classroom exercise

A controller reports low average tracking error, but clips its torque in 40% of steps. What evidence is missing before claiming robustness?

<!-- end present -->

**Discussion guide:** inspect peak errors, constraint violations, failure cases, disturbance response, and the tested operating region. Average error alone can hide rare loss of control. A finite test suite establishes empirical performance within that suite, not a global stability proof.

<!-- present -->

### Where the torque limit first changes the response

<figure class="lecture-figure"><img src="images/torque-limit.png" alt="Angle error and applied torque for the same joint with unlimited torque and a 3 N m actuator limit."><figcaption>Both runs start 1 rad from the target with zero velocity. The flat segment at −3 N m marks the time when the motor cannot realize the requested feedback.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** When do the two angle traces first disagree, and which signal explains it? Both begin at rest. The clipping changes acceleration immediately. Point to the flat applied torque before interpreting the slower motion.

<!-- end discuss -->

### Diagnose a slow joint from two measurements

In the preceding gain calculation, the inertia is $0.5$ kg m². The first requested torque is $-8$ N m. An ideal motor would produce an initial acceleration of $-16$ rad/s². The limited motor produces $-6$ rad/s². Both position traces have the same initial slope because the joint starts at rest. The first visible difference is their curvature. Watching the position trace alone, one might blame excess inertia. The flat portion of the applied-torque trace distinguishes saturation.

Once $|-8e-3.2v|$ falls below 3 N m the actuator can follow the request again. The motor eventually applies positive torque while the angle is still positive. At that instant the joint is moving toward its goal and the velocity term asks the motor to brake. Identify that sign change before running the P02 joint-feedback exercise. A sign change near the target can be evidence of well-timed braking.

**Board problem.** Repeat the release with an initial error of 0.25 rad. The first command is $-2$ N m. In this gravity-free example the initial acceleration should match the unlimited run at the smaller displacement. If it differs immediately in MuJoCo, inspect the applied generalized torque, passive forces and model inertia. Spong's independent joint control chapter provides the corresponding motor-and-link interpretation. [@spong]

<!-- present -->

## Robot-specific details

Joint-space PD is convenient for independent hinge joints. For a ball or free joint, compute a tangent-space position error instead of subtracting qpos arrays. A gain on orientation error should multiply three rotational components.

<!-- end present -->

A motor command equals joint torque only for the declared direct, unit-gear actuator. With transmissions, activation dynamics, or position actuators, ctrl has a different interpretation. Inspect qfrc_actuator before interpreting a gain numerically.

<!-- present -->

## Browser experiment: joint feedback on Go2

**Predict first:** what happens to joint error and motor torque when proportional gain increases? Can joint-angle feedback alone guarantee that a floating robot balances?

<!-- end present -->

The experiment applies the same PD gains to all twelve torque-controlled joints. A selected joint can receive a target offset from the home pose:

$$
\tau_i^{\mathrm{requested}}=K_p(q_i^\star-q_i)-K_d v_i.
$$

$$
\tau_i=\operatorname{clip}(\tau_i^{\mathrm{requested}},\tau_i^{\min},\tau_i^{\max}).
$$

The six floating-base velocity coordinates are unactuated. This is a joint-regulation experiment, not a locomotion or whole-body balance controller. The plots distinguish requested torque from applied actuator torque after limits.

<iframe allowfullscreen class="lecture-experiment" src="../../experiments/go2/?lesson=control" title="Go2 joint PD feedback experiment with live state and torque plots" loading="lazy" height="1050"></iframe>

[Open the feedback experiment in a full page](../../experiments/go2/?lesson=control). Keep the initial height and disturbance schedule fixed when comparing gains. Save Run A, reset, and change one parameter. Inspect saturation and base motion as well as joint tracking. Download the CSV and settings to retain the experiment; plots retain the last fifteen simulated seconds. The browser and Python practices use MuJoCo 4.0.0. Compare physical quantities and assumptions before comparing trajectories across backends or solver settings.
