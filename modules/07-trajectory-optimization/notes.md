The cart-pole from lecture 5 could catch a small fall and settle upright. Now release it from rest with the pole hanging down. The cart must build angular speed, reverse direction and arrive under the pole in time to catch it. We know how to balance at the end. What would we need to know to apply LQR halfway through?

<!-- present -->

## Move the linearization with the cart-pole

Suppose someone gives us a swing: a state $\bar x_k$ and cart force $\bar u_k$ at every sample. Write the tracking error as $e_k=x_k-\bar x_k$ and the force correction as $\delta u_k=u_k-\bar u_k$. For the sampled dynamics $x_{k+1}=F(x_k,u_k)$, the next error is approximately
$$
e_{k+1}\approx \underbrace{F(\bar x_k,\bar u_k)-\bar x_{k+1}}_{\text{nominal step error}}+A_ke_k+B_k\delta u_k .
$$
If the supplied force takes the nominal state to the next knot, what happens to the first term?

<!-- end present -->
<!-- discuss -->

**Discuss.** It vanishes at every knot of a feasible rollout. The pole can be moving quickly while its tracking error stays zero. At an equilibrium this cancellation is the familiar trim condition, with the same reference state at every knot.

<!-- end discuss -->

Here $A_k$ and $B_k$ are the Jacobians of the sampled step at $(\bar x_k,\bar u_k)$. An arbitrary sequence of poses can leave a nominal step error even with perfect sensing. In continuous time the corresponding term is $f(\bar x(t),\bar u(t))-\dot{\bar x}(t)$. Tedrake uses this cancellation to derive a linear, time-varying error model for a nonlinear maneuver. [@mit-lqr] [@mit-trajectory-stabilization]

<!-- present -->

## Which force should the motor apply on the nominal swing?

Use the finite-horizon Riccati recursion from lecture 5 with $A_k,B_k$ and the tracking-error weights. It gives a gain $K_k$ at each sample. During execution, apply
$$
u_k=\bar u_k-K_k(x_k-\bar x_k).
$$
If the pole passes through horizontal exactly on time, the feedback correction is zero. The motor still applies $\bar u_k$. That feedforward force produces the planned motion.

<!-- end present -->

If the swing ends at an upright equilibrium that can be stabilized, one can append the upright regulator and initialize the backward sweep with its Riccati matrix. The P05 swing-up instead uses a finite terminal penalty and measures how close it comes to upright. In both cases a tracker needs a reference state **and** force at each sample. Starting with just the hanging pose, the rail and a deadline, how do we obtain those pairs? [@mit-lqr]

<!-- present -->

## Choose decision variables for a maneuver

Given initial state $x_0$, dynamics $f$ and constraints, choose an input history minimizing terminal cost plus accumulated stage cost. Direct shooting optimizes commands and integrates the states. Direct transcription also optimizes the states and enforces the dynamics with equality constraints. The same goal can be a soft terminal penalty or a hard terminal constraint, with different feasibility consequences. [@mit-trajopt]

<!-- end present -->

For the swing-up, specify the rail length, motor force and duration $T$. Let $x=(p,\theta,\dot p,\dot\theta)$ with $\theta=0$ upright and $\theta=\pi$ hanging. An experiment starts hanging at rest and prices the terminal error relative to upright at the center of the rail. A continuous formulation is
$$
\min_{x(\cdot),u(\cdot)}\ \phi(x(T))+\int_0^T L(x(t),u(t))\,dt,\qquad
\dot x=f(x,u),\quad x(0)=x_{\rm start},\quad c(x,u)\le0.
$$
Choose $N$ intervals of length $h=T/N$. Under a held force, an integrator gives a sampled transition $F(x_k,u_k)$ and a left-endpoint rule gives $\ell_k=hL(x_k,u_k)$. Retain the factor $h$ when refining the grid so the same duration of effort carries the same weight. With a free final time, $h$ also becomes a decision variable in the transitions and running cost. Specify a positive duration range and what time costs the robot.

<!-- present -->

## Where does the effect of the first force appear?

In shooting, a change to $u_0$ alters every later state. With $A_k=F_x$ and $B_k=F_u$ on the rollout, its effect at the last knot is $A_{N-1}\cdots A_1B_0$. In multiple shooting, choose the states at several segment boundaries, integrate each segment separately and require its end to match the next start. Shorter products improve control over numerical conditioning, at the price of extra unknowns and matching equations. [@mit-trajopt]

<!-- end present -->

<!-- present -->

## Iterative LQR

Tracking LQR corrects errors around a supplied motion. To improve the motion itself, begin with a guess for the forces and roll it out through the nonlinear dynamics. The rollout gives a feasible sequence of states, even if it ends far from upright. Around each state and input, approximate the transition by a linear map and cost by a quadratic. A backward Riccati sweep gives a feedforward correction $k_t$ and a feedback gain $K_t$. Test the updated input $u'_t=u_t+\alpha k_t+K_t(x'_t-x_t)$ in a new nonlinear rollout. Shorten the step if the cost grows. Accept an improving rollout and repeat. Plot cost against accepted iteration and inspect the actual force on each sweep.

<!-- end present -->

<details class="derivation">
<summary>Where do the two terms in an iLQR update come from?</summary>

At one knot let $A,B$ be the Jacobians of the sampled transition and $v,P$ the gradient and Hessian of the next value function along the current rollout. Use $\ell$ for the stage cost. Substituting $A\delta x+B\delta u$ into its quadratic approximation gives the input terms
$$
g=\ell_u+B^\top v,\qquad H=\ell_{uu}+B^\top P B,\qquad D=\ell_{ux}+B^\top P A.
$$
Stationarity in the input requires $H\delta u=-g-D\delta x$. Solve $Hk=-g$ for the change to the nominal action and $HK=-D$ for feedback on a perturbed state. This lecture includes the minus sign in $K$. At hover, the LQR lecture instead writes the command as $-K_{\rm LQR}x$. If the curvature is poorly conditioned, regularize the backward pass and check the candidate step on a nonlinear rollout. [@mit-trajopt]

To carry the solution one step earlier, define $q_x=\ell_x+A^\top v$ and $Q_{xx}=\ell_{xx}+A^\top P A$. Substituting the minimizing input into the quadratic gives $v_k=q_x+D^\top k$ and $P_k=Q_{xx}+D^\top K$ for a positive definite, unregularized $H$. Start with $v_N=\phi_x$ and $P_N=\phi_{xx}$. This recursion prices the change in future commands as well as the change in the state. During line search, scale the feedforward term by $\alpha$ and recompute the feedback term from the candidate state at **each** knot.

</details>

<!-- present -->

### Work one iLQR correction by hand

Take the local scalar transition $x_1=x_0+u$, terminal cost $x_1^2/2$, and input cost $u^2/2$. From $x_0=1$ with nominal $u=0$, the cost is $0.5$. The local cost slope in $u$ is 1 and its curvature is 2. The full correction is $-1/2$, giving $x_1=0.5$ and a total cost of $0.25$.

<!-- end present -->

For a perturbed initial state $1+\delta x$, the minimizing input is $-0.5-0.5\delta x$. The first term corrects the nominal plan. The second corrects departures from that plan during the forward pass. In this scalar quadratic example the local prediction is exact. On a swinging cart-pole, a large proposed step can make the local model inaccurate. Roll out several step sizes and compare actual costs before accepting the update. This gives students a way to debug iLQR one pass at a time.

<!-- present -->

## Direct collocation

The shooting rollout determines every cart position from the force history. To put a rail bound directly on a position, give the optimizer the positions and forces as separate variables. In direct collocation it chooses both states and forces at the knots. For interval length $h$, the trapezoidal defect is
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

### Work one interval by hand

Consider a cart with position $p$, speed $v$, and acceleration input $u$. Start from rest and hold $u=2$ m/s² for $h=0.1$ s. Guess the next knot at $(p_1,v_1)=(0,0.2)$. The velocity defect is zero. The position defect is $0-0-(0.1/2)(0+0.2)=-0.01$ m. Moving the position knot to 0.01 m removes the defect. A solver uses many such residuals at once. A rail bound constrains a knot position directly. Between-knot behavior must still be checked by interpolation or replay.

For the nonlinear cart-pole, the analytic plant evaluates slopes at the chosen states and forces. When replaying trapezoidal collocation, interpolate the force between the knots. The iLQR rollout instead holds one force per shooting interval. Applying the wrong hold model changes the dynamics against which a controller is being judged. Tedrake's trajectory optimization chapter illustrates both the choice of decision variables and the collocation midpoint construction. [@mit-trajopt]

<!-- present -->

### Can a trajectory cross the rail with zero defect?

Take a 0.4 s interval with $p_0=0.99$ m, $v_0=0.2$ m/s and constant acceleration $-1$ m/s². The exact endpoint is $p_1=0.99$ m, $v_1=-0.2$ m/s. Both knots satisfy $p\le1$ m and both trapezoidal defects vanish. Inside the interval, $p(t)=0.99+0.2t-t^2/2$ reaches **1.01 m** at $t=0.2$ s, where the velocity crosses zero. Even exact integration at the knots would miss this violation.

<!-- end present -->

For a polynomial rail coordinate, check endpoints and every interior root of its time derivative. On a general nonlinear path, sample the interpolant and evaluate both the path constraint and the dynamics residual $\dot x_{\rm interp}(t)-f(x_{\rm interp}(t),u_{\rm interp}(t))$. The first quantity locates physical limit violations. The second locates intervals where the interpolation poorly represents the model. Refine suspect intervals and seed the new knots from the previous solution. Finite sampling can still miss a narrow peak. Kelly's worked examples show how to construct the interpolation for trapezoidal and Hermite–Simpson solutions. [@kelly-collocation]

<details class="derivation">
<summary>What step does the nonlinear solver take to repair a bad knot?</summary>

Collect the knots and forces in $z$, the dynamics defects in $d(z)$, and path inequalities in $c(z)\le0$. Sequential quadratic programming (SQP) chooses a step $p$ by solving a quadratic approximation with linearized constraints. Its subproblem is
$$
\min_p\ \nabla J(z)^\top p+\tfrac12 p^\top Wp,\qquad
d(z)+D d(z)p=0,\quad c(z)+D c(z)p\le0 .
$$
Here $D$ denotes a Jacobian and $W$ approximates the Hessian of the Lagrangian. For the 0.1 s cart interval with position defect $-0.01$ m, holding both velocities and the first position fixed leaves a single correction of $+0.01$ m to the second position. In the full swing-up, neighboring defect rows share that knot. Their QP computes the corrections together. A line search can shorten the step after evaluating cost and constraint violation on the nonlinear model, then the solver linearizes again. The collocation implementation uses SLSQP to solve these local quadratic subproblems. [@rawlings-mpc]

</details>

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

### Solve both plans and replay their commands

Run from the repository's P05 environment. With 45 knots, collocation chooses 45 four-component states and 45 scalar forces. Four initial-state rows and 44 four-component defects supply 180 equalities. Shooting chooses 44 held forces and generates all 45 states by integration. Both solvers price terminal error. The rail and force limits enter the collocation solve explicitly.

~~~python
import numpy as np
from forc.swingup import SwingUp, replay

swing = SwingUp(knots=45, seconds=2.4)
xc, uc, defect = swing.collocation(rail=1.5, limit=20.)
xi, ui, costs = swing.ilqr()
slopes = swing.derivative(xc, uc)
rows = np.diff(xc, axis=0) - swing.dt * (slopes[:-1] + slopes[1:]) / 2
print("max defect by state", np.max(np.abs(rows), axis=0))
print("largest collocation residual", defect)
print("iLQR initial and final cost", costs[0], costs[-1])
for name, planned, forces, linear in [
    ("collocation", xc, uc, True), ("iLQR", xi, ui, False)
]:
    actual = replay(swing, forces, linear=linear, substeps=8)
    angle = (actual[-1, 1] + np.pi) % (2 * np.pi) - np.pi
    print(name, abs(planned[:, 0]).max(), abs(forces).max(),
          abs(actual[:, 0]).max(), angle)
~~~

Read each row as peak planned travel (m), peak planned force (N), peak replay travel sampled at knot times (m), and replayed terminal angle (rad). For collocation, inspect all rows of the defect if one coordinate dominates the maximum. For iLQR, inspect the accepted costs and the seed trajectory if progress stalls. A nonlinear swing-up can have several locally optimal maneuvers.

**What would you change first?** To test discretization, refine both knot spacing and simulation step while keeping duration and actuator limits fixed. To test disturbance rejection, keep the nominal plan fixed and add trajectory feedback. These are different experiments. The swing-up notebook exposes the two force hold conventions so students can reproduce the table before changing either one.

<!-- present -->

## Replay the optimized swing-up

Switch between collocation and iLQR. Replay each plan once undisturbed, then apply a pulse to the cart and compare the pole angle with the planned curve. [Open the swing-up lab](../../experiments/control/?task=cartpole).

<!-- end present -->

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Replay the optimized swing-up" src="../../experiments/control/?task=cartpole&amp;embed=1"></iframe>

<!-- present -->

## What does feedback do after the plan is computed?

On the saved collocation swing the planned terminal angle error is less than 0.001 rad. The open-loop replay finishes about 0.268 rad from upright. Replay uses the planned forces even as the state drifts. A time-varying LQR tracker would measure the error at each sample and adjust the force using the gain for that part of the swing. Which of these two controllers can react to a small push?

<!-- end present -->

### Catch the same perturbed swing with time-varying LQR

Recreate the iLQR plan from the preceding Python example. At the midpoint, give the pole an extra 0.05 rad/s of angular velocity. Use the planning model in both runs so the only change is whether the motor corrects the measured error. The following backward pass uses the positive gain convention $u=\bar u-Ke$ from lecture 5.

~~~python
import numpy as np
from forc.swingup import SwingUp, Q, R, FINAL

swing = SwingUp(knots=45, seconds=2.4)
states, forces, _ = swing.ilqr()
gains = np.empty((len(forces), 4))
P = FINAL.copy()
eps = 1e-5
for k in reversed(range(len(forces))):
    x, u = states[k], forces[k]
    A = np.column_stack([
        (swing.step(x + dx, u) - swing.step(x - dx, u)) / (2 * eps)
        for dx in eps * np.eye(4)
    ])
    B = (swing.step(x, u + eps) - swing.step(x, u - eps)) / (2 * eps)
    K = (B @ P @ A) / (swing.dt * R + B @ P @ B)
    gains[k] = K
    closed = A - np.outer(B, K)
    P = swing.dt * (Q + R * np.outer(K, K)) + closed.T @ P @ closed

for tracking in (False, True):
    x = states[0].copy()
    for k, nominal in enumerate(forces):
        if k == len(forces) // 2:
            x[3] += 0.05
        force = nominal - gains[k] @ (x - states[k]) if tracking else nominal
        x = swing.step(x, np.clip(force, -20., 20.))
    print(tracking, x[1] - states[-1, 1])  # terminal angle relative to the plan
~~~

<!-- present -->

### Which controller catches the disturbed pole?

In the 2.4 s swing, a 0.05 rad/s change in pole velocity at 1.2 s leaves the open-loop run **1.20 rad** from its planned terminal angle. With the time-varying gain, the terminal deviation is **0.00019 rad**. Both runs have the same initial state, force limit and disturbance. The tracker uses the original plan throughout. What might you have to change if the corrected swing ran out of rail?

<!-- end present -->

<!-- present -->

## Exercise and practice

Repeat the cart-pole collocation solve with 89 knots over the same 2.4 s. Predict which measurements will change. Record the planned terminal angle, the replayed terminal angle, peak cart travel and the largest defect by state. Then replay the original 45-knot plan with 16 simulator substeps per interval. Which comparison isolates the effect of the replay timestep?

<!-- end present -->

**Answer guide.** At 89 knots the planning interval halves. Use four simulator substeps per interval to match the original 45-knot, eight-substep replay timestep. This comparison changes the planning grid and can also change the local solution. The 45-knot replay with 16 substeps keeps the optimized inputs fixed and changes only the simulation timestep. Compare terminal errors and peak travel in physical units. A small defect reports agreement with the collocation equations even if a separately integrated plant departs from the planned path.

In the course environment, the 45-knot plan replayed with 16 substeps ended at about $-0.595$ rad, compared with $+0.268$ rad at eight. The 89-knot solve with four substeps ended at about $-1.537$ rad in replay, although the planned terminal angle was within $0.0004$ rad of upright. Plot the angle histories to find where they separate. Refining a collocation grid alone gives no monotonic improvement guarantee for open-loop tracking on the simulator.

<!-- present -->

## After a push, where should the next plan start?

Pause the swing after a disturbance. You have the measured cart position and pole velocity, the original force sequence and the remaining rail. A tracker can adjust today's force around the saved swing. Suppose you also want to change where the cart reverses direction. Use the measured state as a new initial condition and optimize the remaining motion. Lecture 7 turns this operation into a controller by repeating it at every update. [Lecture 7 · Model predictive control](../../modules/06-mpc/notes.md)

<!-- end present -->

## Further study

The swing-up notebook uses the two planners above. The following sections develop their derivatives, extend iLQR to additional constraints, and examine how a change of contact affects a humanoid maneuver.

<details class="derivation">
<summary>Differentiate the cost of a shooting rollout backward</summary>

Let $\lambda_k$ be the gradient of the remaining cost with respect to $x_k$ when all subsequent commands are held fixed. A perturbation in $x_k$ changes the current cost directly and shifts the next state by $A_k\delta x_k$. The chain rule gives
$$
\lambda_N=\phi_x(x_N),\qquad
\lambda_k=\ell_x+A_k^\top\lambda_{k+1},\qquad
(\nabla_U J)_k=\ell_u+B_k^\top\lambda_{k+1}.
$$
One reverse sweep computes the gradient for every force. MIT's 2009 notes derive the continuous-time adjoint in §12.3.1. Here we differentiate the discrete step used for the forward rollout, including its integration scheme. At a stationary unconstrained plan these input gradients vanish. With active bounds, the corresponding constraint forces in the stationarity equations can balance a nonzero gradient. [@mit-trajopt-2009]

</details>

### Check a swing-up gradient before optimizing

Run the block in the P05 environment. Give the cart a short sequence of held forces and differentiate its terminal and running costs. The experiment checks what happens when several forces change together. A directional derivative also catches a missing timestep or a costate read one knot too early.

~~~python
import numpy as np
from forc.swingup import SwingUp, START, Q, R, FINAL

problem = SwingUp(knots=9, seconds=0.4)
forces = np.linspace(-1., 2., 8)

def rollout(commands):
    states = [START]
    for force in commands:
        states.append(problem.step(states[-1], force))
    return np.array(states)

states = rollout(forces)
costate = FINAL @ states[-1]
gradient = np.empty_like(forces)
eps = 1e-5
for k in reversed(range(len(forces))):
    x, u = states[k], forces[k]
    columns = [(problem.step(x + dx, u) - problem.step(x - dx, u)) / (2 * eps)
               for dx in eps * np.eye(len(x))]
    A = np.column_stack(columns)
    B = (problem.step(x, u + eps) - problem.step(x, u - eps)) / (2 * eps)
    gradient[k] = problem.dt * R * u + B @ costate
    costate = problem.dt * (Q @ x) + A.T @ costate

direction = np.linspace(1., -0.5, len(forces))
plus, minus = forces + eps * direction, forces - eps * direction
slope = (problem.cost(rollout(plus), plus) -
         problem.cost(rollout(minus), minus)) / (2 * eps)
np.testing.assert_allclose(gradient @ direction, slope, rtol=1e-5)
print(gradient @ direction, slope)
~~~

Both calculations give about $76.477$ cost units per unit step along this direction. Reversing the direction reverses the sign. Shrinking the finite-difference step eventually loses precision when two nearly equal costs are subtracted.

### What curvature does full DDP add?

Consider a scalar nonlinear step $F(x,u)=x+u+u^2/2$ at $(x,u)=(1,0)$. With terminal cost $F^2/2$ and effort $u^2/2$, both iLQR and differential dynamic programming (DDP) predict a slope of 1. iLQR predicts input curvature 2. Full DDP also sees that the input changes the slope of the dynamics, giving curvature 3. Their proposed feedforward steps are $-1/2$ and $-1/3$. Test either on the original cost.

<details class="derivation">
<summary>Compute the curvature without storing a dynamics Hessian for each state</summary>

Write $z=(x,u)$ and freeze $v$, the next value gradient at the nominal successor. The Hessian of the local state–action value contains
$$
\ell_{zz}+F_z^\top P F_z+\nabla_z^2\big(v^\top F(z)\big).
$$
iLQR keeps the first two terms. DDP includes the last, whose input–input block in the example is $v F_{uu}=1$. The correction vanishes for affine dynamics or zero next-value gradient. For a robot with many joints, differentiating the scalar $v^\top F$ computes the contraction directly. Nganga and Wensing exploit rigid-body dynamics structure to evaluate it efficiently and benchmark both methods on multi-link systems. The extra curvature can be indefinite, so the backward pass still needs a positive input solve and the forward pass still needs an acceptance test. [@ddp-rigid-body]

</details>

### How can iLQR price a violated constraint?

Add a lower limit $u\ge-0.25$ to the linear one-step example. At the constrained minimum the robot would still benefit from pushing harder. The multiplier measures that benefit. An augmented Lagrangian (AL) method alternates two operations. Improve a trajectory with the multipliers held fixed, then update the multipliers from the constraint residuals. In AL-iLQR the inner trajectory improvement uses an iLQR backward pass and nonlinear rollout. [@al-ilqr]

For an equality $e=0$ add $\lambda e+\rho e^2/2$ to its knot cost, then update $\lambda\gets\lambda+\rho e$. For an inequality $c\le0$, one projected formulation adds $([\lambda+\rho c]_+^2-\lambda^2)/(2\rho)$ and updates $\lambda\gets[\lambda+\rho c]_+$, where $[a]_+=\max(0,a)$. Include terminal constraints in the terminal cost. Intermediate plans can violate bounds. Check the largest equality residual and positive inequality violation alongside stationarity. Increase $\rho$ if violations stall. Large penalties can make the inner solve poorly conditioned.

### Run the multiplier update on one control

Here the base cost is $J(u)=[u^2+(1+u)^2]/2$ and $c(u)=-u-0.25$. At $u=-0.25$, the cost slope is $0.5$ and the constraint slope is $-1$, so stationarity predicts $\lambda=0.5$. This example starts on the active branch of the augmented cost and stays there. Its quadratic inner problem takes one exact step.

~~~python
rho, multiplier = 2., 0.
for iteration in range(20):
    force = (multiplier - 1. - 0.25 * rho) / (2. + rho)
    residual = -force - 0.25
    multiplier = max(0., multiplier + rho * residual)
    if iteration in (0, 1, 19):
        print(iteration + 1, force, residual, multiplier)
~~~

The first two forces are $-0.375$ and $-0.3125$. The violation halves on each outer iteration while the multiplier approaches $0.5$. In a multi-knot AL-iLQR implementation, differentiate the augmented stage cost at each knot and use its derivatives in the same backward sweep. The P05 cart-pole iLQR baseline uses the ordinary stage cost, so its force and rail margins must be measured on the resulting trajectory.

<details class="derivation">
<summary>When can the geometry of a path determine its controls?</summary>

The archived lecture gives a wheeled robot with $\dot x=v\cos\theta$, $\dot y=v\sin\theta$, $\dot\theta=\omega$. Choose a twice-differentiable planar path with nonzero speed and take the forward-driving branch. Its tangent determines $\theta=\operatorname{atan2}(\dot y,\dot x)$ and $v=\sqrt{\dot x^2+\dot y^2}$. Differentiating the heading gives $\omega=(\dot x\ddot y-\dot y\ddot x)/v^2$. This reconstruction from outputs and their derivatives is differential flatness. A circle of radius $r$ traversed counterclockwise at constant speed requires $\omega=v/r$. At a stop the tangent no longer determines the heading. Check speed and turn-rate bounds on the reconstructed commands before tracking the path. [Original FORC trajectory optimization slides](../../downloads/legacy-trajectory-optimization.pdf)

</details>

### Apply the idea to legs

The cart-pole keeps the same pivot throughout its swing. For legs, the set of contacts changes which forces a plan can use. For a trot, draw the two diagonal stance pairs. A force variable at a swinging foot must be zero; a stance foot can push on the ground within friction and normal-force limits. For a humanoid step, unloading one foot shrinks the support region. A supplied contact schedule fixes which constraints apply in each phase. In the G1 flip lab the motion reference is supplied and contacts arise in the simulation. Read the planned poses and foot loads together to identify the intervals in which ground contact can accelerate the robot. [G1 tracking practice](../../practices/p05-predictive-control/README.md) [@g1-flip].

### Read a humanoid flip from its contacts

<figure class="lecture-figure"><img src="images/g1-flight.png" alt="Six MuJoCo renders of planned G1 poses from crouch through landing above the simulated left and right foot loads."><figcaption>P05 G1 flip. The top row shows planned poses at a common camera height. The tracking replay below records foot loads at takeoff, during flight and on landing.</figcaption></figure>

**Discuss.** During which part of the flip can the ground change total linear momentum? Read the foot loads first and then inspect the poses. During flight gravity still acts, and joint motion can move the pelvis relative to the center of mass.

Pause the G1 replay around 2.3 s. In flight, leg reconfiguration changes the pose while gravity accelerates the system COM downward. The pelvis can move relative to that COM. On landing, foot forces restore the ability to change total linear momentum through contact. In the [tracking notebook](../../practices/p05-predictive-control/g1_flip.ipynb), inspect a window that straddles takeoff. Compare the predicted takeoff pose with the measured loss of foot load. The optimizer is tracking a supplied maneuver here. Swing-up illustrates the different problem of discovering the maneuver from a goal. [@g1-flip]

### Inspect the G1 flip

Scrub through takeoff and landing. At which frame does the measured pelvis depart most clearly from the reference? [Open the G1 tracking replay](../../experiments/control/?task=g1).

Hold Ctrl and right-drag during playback to start a live MuJoCo run from that frame. The browser replays the saved actuator commands after your push. Compare its response with the original recording on the next loop. This tests sensitivity to a disturbance while holding the command sequence fixed.

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Inspect the G1 flip" src="../../experiments/control/?task=g1&amp;embed=1"></iframe>
