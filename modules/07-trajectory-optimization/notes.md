A regulator needs a reference to follow. Trajectory optimization constructs one by searching for a dynamically feasible motion from a specified start.

<!-- present -->

## Choose decision variables for a maneuver

Given initial state $x_0$, dynamics $f$ and constraints, choose an input history minimizing terminal cost plus accumulated stage cost. Direct shooting optimizes commands and integrates the states. Direct transcription also optimizes the states and enforces the dynamics with equality constraints. The same goal can be a soft terminal penalty or a hard terminal constraint, with different feasibility consequences. [@mit-trajopt]

<!-- end present -->

<!-- present -->

## Direct collocation

One way to describe a maneuver is to give the optimizer a candidate path that it can reshape. In direct collocation it chooses both states and forces at the knots. For interval length $h$, the trapezoidal defect is
$$d_k=x_{k+1}-x_k-\tfrac h2[f(x_k,u_k)+f(x_{k+1},u_{k+1})].$$
Set every defect to zero and impose state and input bounds at the knots. The solver can move a state knot directly even when its first guess violates dynamics. Inspect the maximum defect and simulate the interpolated commands on a finer grid. A tiny defect at the knots and a visible open-loop replay error can coexist.

<!-- end present -->



<!-- present -->

## The Hermite–Simpson midpoint

Imagine drawing one interval through its two endpoint states with endpoint slopes supplied by the equations of motion. These four conditions determine a cubic. Evaluate its midpoint state, interpolate the input there, and require the slope of the cubic to match the physical derivative. The resulting state increment is $h(f_k+4f_c+f_{k+1})/6$. This adds a dynamics check inside the interval. Tedrake illustrates the geometry and the archived FORC lecture develops the transcription [@mit-trajopt].

<!-- end present -->




<details class="derivation">
<summary>Recover the midpoint condition from endpoint slopes</summary>

Write $x(s)$ as a cubic on normalized time $s\in[0,1]$. Fix its endpoint values and slopes $h f_k,h f_{k+1}$. Evaluating the resulting Hermite interpolant halfway gives
$$x_c=\tfrac12(x_k+x_{k+1})+\tfrac h8(f_k-f_{k+1}).$$
With piecewise linear input, take $u_c=(u_k+u_{k+1})/2$. Equating the interpolant's midpoint time derivative to $f(x_c,u_c)$ yields $x_{k+1}-x_k=h(f_k+4f_c+f_{k+1})/6$. Check constraints between knots during verification. [@mit-trajopt]

</details>

<!-- present -->

## Iterative LQR

In collocation the solver can move a knot state and then repair the dynamics defect. In iLQR it changes the inputs and obtains every state by rolling out the nonlinear plant. Start with a nominal input sequence and simulate it forward. Around each state and input, approximate the transition by a linear map and cost by a quadratic. A backward Riccati sweep gives a feedforward correction $k_t$ and a feedback gain $K_t$. Test the updated input $u'_t=u_t+\alpha k_t+K_t(x'_t-x_t)$ in a new nonlinear rollout. Shorten the step if the cost grows. Accept an improving rollout and repeat. Plot cost against accepted iteration and inspect the actual force on each sweep.

<!-- end present -->



<details class="derivation">
<summary>Where do the two terms in an iLQR update come from?</summary>

At one knot let $A,B$ be the Jacobians of the sampled transition and $v,P$ the gradient and Hessian of the next value function along the current rollout. Use $\ell$ for the stage cost. Substituting $A\delta x+B\delta u$ into its quadratic approximation gives the input terms
$$
g=\ell_u+B^\top v,\qquad H=\ell_{uu}+B^\top P B,\qquad D=\ell_{ux}+B^\top P A.
$$
Stationarity in the input requires $H\delta u=-g-D\delta x$. Solve $Hk=-g$ for the change to the nominal action and $HK=-D$ for feedback on a perturbed state. This lecture includes the minus sign in $K$. At hover, the LQR lecture instead writes the command as $-K_{\rm LQR}x$. If the curvature is poorly conditioned, regularize the backward pass and check the candidate step on a nonlinear rollout. [@mit-trajopt]

</details>

### Work one interval by hand

Consider a cart with position $p$, speed $v$, and acceleration input $u$. Start from rest and hold $u=2$ m/s² for $h=0.1$ s. Guess the next knot at $(p_1,v_1)=(0,0.2)$. The velocity defect is zero. The position defect is $0-0-(0.1/2)(0+0.2)=-0.01$ m. Moving the position knot to 0.01 m removes the defect. A solver uses many such residuals at once. A rail bound constrains a knot position directly. Between-knot behavior must still be checked by interpolation or replay.

For the nonlinear cart-pole, the analytic plant evaluates slopes at the chosen states and forces. When replaying trapezoidal collocation, interpolate the force between the knots. The iLQR rollout instead holds one force per shooting interval. Applying the wrong hold model changes the dynamics against which a controller is being judged. Tedrake's trajectory optimization chapter illustrates both the choice of decision variables and the collocation midpoint construction. [@mit-trajopt]

<!-- present -->

### Work one iLQR correction by hand

Take the local scalar transition $x_1=x_0+u$, terminal cost $x_1^2/2$, and input cost $u^2/2$. From $x_0=1$ with nominal $u=0$, the cost is $0.5$. The local cost slope in $u$ is 1 and its curvature is 2. The full correction is $-1/2$, giving $x_1=0.5$ and a total cost of $0.25$.

<!-- end present -->

For a perturbed initial state $1+\delta x$, the minimizing input is $-0.5-0.5\delta x$. The first term corrects the nominal plan. The second corrects departures from that plan during the forward pass. In this scalar quadratic example the local prediction is exact. On a swinging cart-pole, a large proposed step can make the local model inaccurate. Roll out several step sizes and compare actual costs before accepting the update. This gives students a way to debug iLQR one pass at a time.

<!-- present -->

## How the two methods construct motion

<figure class="lecture-figure"><img src="images/two-methods.png" alt="Left: cubic interpolation of one knot interval for the midpoint construction. Right: actual accepted iLQR swing-up trajectories."><figcaption>Left: cubic interpolation of one knot interval for the midpoint construction. Right: actual accepted iLQR swing-up trajectories.</figcaption></figure>

<!-- end present -->
<!-- present -->

## Application: plan and replay a swing-up

Use the same cart, duration, start and evaluation metrics. Compare peak cart travel, requested force, final angle, and open-loop replay. Tighten the collocation rail bound and observe which part of the swing changes. Basic iLQR here uses an unconstrained backward pass. If its solution exceeds the motor limit, MuJoCo clips the command during replay. Report the resulting deviation. [Run the cart-pole notebook](../../practices/p05-predictive-control/swingup.ipynb).

<!-- end present -->



<!-- present -->

### Does the planned swing survive open-loop replay?

| Measurement, 2.4 s swing | Collocation | iLQR |
| --- | ---: | ---: |
| Peak planned cart travel | 1.50 m | 0.64 m |
| Peak planned force | 20.0 N | 18.1 N |
| Planned final angle error | −0.00038 rad | −0.00094 rad |
| Replayed final angle error, wrapped | +0.268 rad | −0.353 rad |

<!-- end present -->

These are the saved 45-knot course plans replayed with eight MuJoCo steps per interval and no corrective feedback. The collocation constraints are satisfied at the planned knots to within a maximum absolute defect of about $3.3\times10^{-10}$. During replay the cart reaches 1.54 m. Even a nearly zero residual in the optimization variables leaves physical tracking to be tested. The replayed terminal angle is wrapped to $[-\pi,\pi)$ for orientation comparison. Plot the entire unwrapped angle history to detect an extra revolution. A single terminal orientation hides how the pole reached it.

**What would you change first?** To test discretization, refine both knot spacing and simulation step while keeping duration and actuator limits fixed. To test disturbance rejection, keep the nominal plan fixed and add trajectory feedback. These are different experiments. The swing-up notebook exposes the two force hold conventions so students can reproduce the table before changing either one.

<!-- present -->

## Replay the optimized swing-up

Switch between collocation and iLQR. Replay each plan once undisturbed, then apply a pulse to the cart and compare the pole angle with the planned curve. [Open the swing-up lab](../../experiments/control/?task=cartpole).

<!-- end present -->

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Replay the optimized swing-up" src="../../experiments/control/?task=cartpole&amp;embed=1"></iframe>

<!-- present -->

## Apply the idea to legs

The cart-pole keeps the same pivot throughout its swing. For legs, the set of contacts changes which forces a plan can use. For a trot, draw the two diagonal stance pairs. A force variable at a swinging foot must be zero; a stance foot can push on the ground within friction and normal-force limits. For a humanoid step, unloading one foot shrinks the support region. A supplied contact schedule fixes which constraints apply in each phase. In the G1 flip lab the motion reference is supplied and contacts arise in the simulation. Inspect one second of predicted motion, commit the first fifth, and move the window. [G1 tracking practice](../../practices/p05-predictive-control/README.md) [@g1-flip].

<!-- end present -->

<!-- present -->

### Read a humanoid flip from its contacts

<figure class="lecture-figure"><img src="images/g1-flight.png" alt="Six MuJoCo renders of planned G1 poses from crouch through landing above the simulated left and right foot loads."><figcaption>P05 G1 flip. The top row shows planned poses at a common camera height. The tracking replay below records foot loads at takeoff, during flight and on landing.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** During which part of the flip can the ground change total linear momentum? Read the foot loads first and then inspect the poses. During flight gravity still acts, and joint motion can move the pelvis relative to the center of mass.

<!-- end discuss -->

Pause the G1 replay around 2.3 s. In flight, leg reconfiguration changes the pose while gravity accelerates the system COM downward. The pelvis can move relative to that COM. On landing, foot forces restore the ability to change total linear momentum through contact. In the [tracking notebook](../../practices/p05-predictive-control/g1_flip.ipynb), inspect a window that straddles takeoff. Match the committed portion of its plan to the measured loss of foot load. The optimizer is tracking a supplied maneuver here. Swing-up illustrates the different problem of discovering the maneuver from a goal. [@g1-flip]

<!-- present -->

## Inspect the G1 flip

Scrub through takeoff and landing. At which frame does the measured pelvis depart most clearly from the reference? [Open the G1 tracking replay](../../experiments/control/?task=g1).

<!-- end present -->

Hold Ctrl and right-drag during playback to start a live MuJoCo run from that frame. The browser replays the saved actuator commands after your push. Compare its response with the original recording on the next loop. This tests sensitivity to a disturbance while holding the command sequence fixed.

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Inspect the G1 flip" src="../../experiments/control/?task=g1&amp;embed=1"></iframe>
