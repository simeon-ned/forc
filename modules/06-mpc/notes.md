Halfway through the cart-pole swing from lecture 6, a push sends the cart toward the rail. The saved force sequence was computed from the hanging start. A time-varying LQR tracker can correct small departures, but its gain has no explicit rail constraint. We now have a new measured state, a motor limit and less room to catch the pole. Which force should we apply next?

<!-- present -->

## Start a fresh plan at the measured state

At control update $t$, set $x_{0|t}=\hat x_t$ and solve for $N$ predicted inputs. The first command $u_{0|t}^\star$ goes to the motor. One sample later, replace the predicted $x_{1|t}^\star$ with the measured $\hat x_{t+1}$ as the start of a new solve. The map from the measurement to that first command is the MPC feedback law. [@mit-trajopt]

<!-- end present -->

The two subscripts answer different questions. In $x_{j|t}$, $j$ counts steps ahead and $t$ identifies when the prediction was made. To warm-start the next solve, shift the unused controls one slot and append a guess for the last one. A fixed-length horizon now reaches one sample farther into the future. If the swing must end at a prescribed clock time, keep that physical deadline in the reference or shorten the remaining horizon.

<!-- present -->

## Read two predictions for the same takeoff

<figure class="lecture-figure"><img src="images/planning-windows.png" alt="Realized pelvis height and predictions from two consecutive G1 planning windows."><figcaption>Each solve predicts 50 control intervals. Shading marks the 10 intervals committed from the first window before the second plan begins. Both dashed traces are saved solver predictions.</figcaption></figure>

<!-- end present -->

At 20 ms per interval, the two solves start 0.2 s apart and their predictions overlap for 0.8 s. Choose a future instant in that overlap, for example 2.4 s. There can be two predictions and one realized height for that instant. To judge a prediction, name the time at which it was made. The solver uses a moving reference through the flip. The G1 tracker uses the iLQR update from lecture 6 to improve each window. Committing ten commands fixes the next 0.2 s of motion before the tracker can optimize again. The usual single-command loop can respond at the next sample. [@g1-flip]

## Build one linear MPC update

The G1 predictions use nonlinear robot dynamics. To calculate the effect of replanning by hand, use a linear sampled model with position and input bounds. The execution rule is the same.

Use $k=0,\ldots,N$ for time **inside one prediction**. At every solve $x_0=\hat x$ is the latest state estimate. In deviations from a fixed trim, the finite-horizon problem is
$$
\min_{x_{0:N},u_{0:N-1}}\ \tfrac12 x_N^\top P_f x_N+
\tfrac12\sum_{k=0}^{N-1}(x_k^\top Qx_k+u_k^\top Ru_k),
\qquad x_{k+1}=Ax_k+Bu_k .
$$
Add admissible state and input sets at their respective samples. With $Q,P_f\succeq0$, $R\succ0$ and affine constraints this is a convex quadratic program (QP). A horizon of $N$ intervals of length $h$ looks $Nh$ seconds ahead. The usual controller commits one interval of that plan.

<!-- present -->

## Condensing and implementation

Stack the future states in $X$ and commands in $U$. Repeated substitution gives $X=S_x\hat x+S_uU$. A ceiling $CX\le d$ becomes a constraint on the commands,
$$
CS_uU\le d-CS_x\hat x .
$$
When a new measurement arrives, which part of this inequality needs updating? For a fixed linear model and horizon the left-hand matrix can be built once.

<!-- end present -->


<details class="derivation">
<summary>Eliminate the predicted states in a two-step problem</summary>

For fixed measurement $\hat x$, substitute the first transition into the second:
$$x_1=A\hat x+Bu_0,\qquad x_2=A^2\hat x+ABu_0+Bu_1.$$
Stack these as $X=S_x\hat x+S_uU$ with $U=(u_0,u_1)$. Substitution into a quadratic objective gives input Hessian $S_u^\top\bar Q S_u+\bar R$ for the half-scaled cost. A state bound $CX\le d$ becomes $CS_uU\le d-CS_x\hat x$. The measurement changes the linear term and bounds at each solve. Tedrake's trajectory optimization chapter compares eliminating states with keeping them as decision variables. [@mit-trajopt]

</details>

### Price a whole input sequence

Stack $x_1,\ldots,x_N$ into $X$ and $u_0,\ldots,u_{N-1}$ into $U$. For $i=1,\ldots,N$, block row $i$ of $S_x$ is $A^i$. Input $u_j$ contributes $A^{i-1-j}B$ to $x_i$ when $j<i$ and zero otherwise. Each column therefore describes the future effect of one control impulse. With $n$ states and $m$ inputs, $S_u$ has $Nn$ rows and $Nm$ columns.

Use $\bar Q=\operatorname{diag}(Q,\ldots,Q,P_f)$ with $N$ blocks and $\bar R=I_N\otimes R$. The price of $x_0$ is constant during this solve. Substitution leaves
$$
J(U)=\tfrac12 U^\top H U+g^\top U+c(\hat x),\qquad
H=\bar R+S_u^\top\bar Q S_u,\quad g=S_u^\top\bar Q S_x\hat x .
$$
Without bounds, solve $HU=-g$. Positive input curvature makes the minimizer unique. Its first block is exactly the first finite-horizon LQR action for the same weights. If $P_f$ is the stabilizing discrete Riccati solution, the backward recursion starts at its fixed point, so this action agrees with infinite-horizon LQR for every $N\ge1$. The same plan solves the constrained problem whenever it satisfies every bound. [@mit-lqr]

<!-- present -->

## Work a terminal bound by hand

Move a slider with $x_{k+1}=x_k+u_k$ in normalized units. Start at $x_0=1$ and take two steps with $Q=R=P_f=1$. LQR chooses $U=(-0.6,-0.2)$ and ends at $x_2=0.2$. Both commands fit the actuator bound $|u_k|\le0.7$. Now require $|x_2|\le0.1$. Which command must change first?

<!-- end present -->
<!-- discuss -->

**Discuss.** Clipping either LQR command leaves the original plan intact. The tighter docking tolerance changes the first action even though the actuator has room in both directions.

<!-- end discuss -->

The unrestricted minimum lies above the terminal interval. At its upper face, $u_1=-0.9-u_0$. Insert this into the cost and differentiate along the face to obtain $3u_0+1.9=0$. Thus $u_0=-19/30$, $u_1=-4/15$, and both commands still fit.

<details class="derivation">
<summary>How can we certify that this choice of active bound is correct?</summary>

Write all bounds as $GU\le b$. At a candidate solution, a row is **active** when it holds with equality. Assign each row a multiplier $\lambda_i$ and form the Lagrangian $J(U)+\lambda^\top(GU-b)$. The Karush–Kuhn–Tucker (KKT) conditions for this QP are
$$
GU\le b,\quad \lambda\ge0,\quad HU+g+G^\top\lambda=0,\quad
\lambda_i(G_iU-b_i)=0\quad\text{for each row }i .
$$
The last condition is *complementary slackness*. A bound with room to spare has zero multiplier. At the proposed docking solution the cost gradient is $(-1/6,-1/6)^\top$. The upper docking row has normal $(1,1)$, so assigning it $\lambda=1/6$ and all other rows zero cancels that gradient. The commands are feasible and the cost is strictly convex, so this certifies the unique minimum. Widen just the upper docking bound by a small $\epsilon$. The optimal cost falls by approximately $\epsilon/6$ while this active set persists. [@boyd-convex]

</details>

### Implement two MPC updates

Run this example in the P05 Python environment. The two rows of the prediction matrix give $x_1=x_0+u_0$ and $x_2=x_0+u_0+u_1$. The terminal interval becomes two bounds on a single row. Only the measurement-dependent terms need updating between solves.

~~~python
import numpy as np
from scipy.optimize import LinearConstraint, minimize

Su = np.array([[1., 0.], [1., 1.]])
H = np.eye(2) + Su.T @ Su

def plan(measured, guess):
    free = np.full(2, measured)
    g = Su.T @ free
    dock = LinearConstraint(Su[-1:], -0.1 - measured, 0.1 - measured)
    result = minimize(lambda u: 0.5 * u @ H @ u + g @ u, guess,
                      jac=lambda u: H @ u + g, method="SLSQP",
                      bounds=[(-0.7, 0.7)] * 2, constraints=[dock],
                      options={"ftol": 1e-12})
    if not result.success:
        raise RuntimeError(result.message)
    return result.x, free + Su @ result.x

u, x = plan(1., np.zeros(2))
np.testing.assert_allclose(u, [-19/30, -4/15], atol=1e-7)
measured = x[0] + 0.1                  # disturbance after the first action
next_u, next_x = plan(measured, [u[1], 0.])
print(u[1], next_u[0], next_x[-1])
~~~

The old second command is about $-0.267$. After the disturbance the measured state is $0.467$. The new two-step problem chooses $-0.280$ and predicts a terminal state of $0.0933$, inside the docking interval. To isolate the effect of the disturbance, set it to zero and solve again. Starting at $0.367$, the new plan would choose $-0.220$. Even in that case the old second command and the new first command differ because the new deadline is one sample later. Try a measurement of $1.6$. Even two full negative commands leave $0.2$, so the new problem is infeasible. The shifted plan supplies a solver starting point, while the estimate sets the physical start.

<details class="derivation">
<summary>What does explicit MPC store for this slider?</summary>

Near the origin the first command is $-3\hat x/5$ and the final state is $\hat x/5$. The terminal bound first becomes active at $\hat x=0.5$ on the positive side. With that face active, substitute $u_1=0.1-\hat x-u_0$ into the objective as above. This branch gives $u_0=(0.1-2\hat x)/3$ until the lower actuator bound is reached at $\hat x=1.1$. The two formulas agree at the switch. Each choice of active constraints gives a linear stationarity system with an affine right-hand side in the measurement. Explicit MPC precomputes such regions and evaluates the corresponding affine law online. The number of regions can grow rapidly with horizon and dimension.

</details>

### When to keep the state variables

One equality $x_{k+1}-Ax_k-Bu_k=0$ couples only three neighboring variable blocks. Keeping these rows makes the QP larger, but its dynamics Jacobian stays sparse and a height bound can be placed directly on each height. In the condensed QP, late state bounds can involve every earlier input. For an unstable $A$, powers of $A$ can make those rows badly scaled. The legacy MPC lecture gives a third construction. Set $u_k=-Kx_k+c_k$ with a stabilizing gain and optimize the corrections $c_k$. Predictions now propagate with $A-BK$. Apply the physical bounds and effort cost to the reconstructed $u_k$. [@mit-trajopt]

For output tracking with $y=Cx$, price $(Cx-r)^\top Q_y(Cx-r)/2$. The induced state curvature is $C^\top Q_y C$ and the linear coefficient is $-C^\top Q_y r$. In the one-axis flight model a height sensor sees position, while prediction also needs vertical velocity. Supply both through a state estimate. Along a moving feasible reference, use the sampled Jacobians $A_k,B_k$ at each knot and express thrust limits relative to the reference thrust there. [Original FORC MPC slides](../../downloads/legacy-mpc.pdf)

The OSQP maintainers give a runnable sparse quadcopter QP. Trace the first block of equality rows in their Python example. With their sign convention those rows read $-x_0=-\hat x$, so both bounds on the rows must become $-\hat x$ at the next measurement. Their example sets up the sparse matrices once, checks the solve status, applies the first input, and updates those bounds in the existing solver. This shows which data can be reused when the model, weights, limits and reference stay fixed. [@osqp-mpc]

<!-- present -->

## Why can a controller that replans every step miss a fixed target?

Suppose the slider drifts by a constant $d$ each sample, so the plant obeys $x^+=x+u+d$. Ask it to hold $x=r$. A planner using $x^+=x+u$ and the one-step cost $[(x+u-r)^2+u^2]/2$ chooses $u=-(x-r)/2$. The true error then obeys $e^+=e/2+d$. Where will the slider settle if $d=0.12$?

<!-- end present -->
<!-- discuss -->

**Discuss.** At steady state $e=2d=0.24$. That persistent error is what makes the nominal law request the $-0.12$ holding command. To hold exactly at $r$, give the planner a model and a steady input target that account for the drift.

<!-- end discuss -->

In a noise-free trial, estimate the bias from one transition, $\hat d=x_k-x_{k-1}-u_{k-1}^{\rm applied}$. The target pair is now $x_s=r,\ u_s=-\hat d$. Predict with the estimated drift and price effort about $u_s$. Minimizing $[(x+u+\hat d-r)^2+(u-u_s)^2]/2$ gives $u=-\hat d-e/2$. With an accurate estimate, the error halves each step.

For a linear plant $x^+=Ax+Bu+E d$ with measured output $y=Cx$, the same target calculation solves $(I-A)x_s-Bu_s=E\hat d$ and $Cx_s=r$ subject to the physical limits. Offset-free tracking requires an attainable equilibrium, enough measurements to estimate the relevant disturbance, and a stabilizing regulator. With noisy measurements, an observer can estimate state and bias together using $d^+=d$ as the disturbance prediction. Rawlings, Mayne and Diehl develop this construction in §1.5. [@rawlings-mpc]

<!-- present -->

## Worked stopping-distance example

A cart moves at 2 m/s toward a wall 1 m away. Maximum braking acceleration is 1 m/s$^2$. Even with instantaneous control, its stopping distance is $v^2/(2a)=2$ m. An optimizer cannot create a feasible collision-free trajectory from this state. Increasing the wall penalty does not change the physical limit.

<!-- end present -->

This distinction matters in controller reports: infeasibility can mean the state is already unrecoverable, the horizon is too short, the terminal condition is too strict, or the numerical solver failed. Log solver status and constraint residuals to distinguish them.

<!-- present -->

### Translate a ceiling into a bound on future commands

Let $z$ be height, $v$ upward velocity and $a=T/m-g$ acceleration relative to hover. A held input gives $z^+=z+hv+h^2a/2$ and $v^+=v+ha$. Start at 1.86 m, climbing at 1 m/s toward a 2 m ceiling, with up to 4 m/s² of braking. Can the vehicle coast for one 50 ms sample before braking?

<!-- end present -->
<!-- discuss -->

**Discuss.** Braking now leaves 1.5 cm of clearance. Coasting one sample consumes 5 cm and leaves the vehicle 3.5 cm above the ceiling at its eventual peak. The next predicted height alone would admit the coast command.

<!-- end discuss -->

To build the QP for this model, use $x=(z-z_{\rm ref},v)$, $A=\left[\begin{smallmatrix}1&h\\0&1\end{smallmatrix}\right]$ and $B=(h^2/2,h)^\top$. Select the first component of each predicted state, add back $z_{\rm ref}$ and bound the resulting heights. The P05 baseline predicts 20 samples at 50 ms, checks both height bounds and shifts the remaining accelerations after each solve. Its implementation prices every predicted state and adds a terminal penalty, so its last predicted state receives both weights. Use the same cost convention when comparing solvers. The full attitude/thrust model from the LQR practice becomes the take-home extension. [Open the predictive-control practice](../../practices/p05-predictive-control/README.md)

<!-- present -->

## Feasibility and safety

If the cart is already inside its stopping distance, changing the solver cannot make a collision-free stop feasible. We must decide how the controller should report or handle that conflict. Soft constraints add penalized slack and can keep a numerical problem solvable. They also permit the modeled violation. Never label a softened collision constraint as a guarantee of collision avoidance. Terminal costs and invariant terminal sets can support stability and recursive-feasibility results under stated assumptions; a finite horizon by itself does not provide those results.

<!-- end present -->

<details class="derivation">
<summary>Why append a terminal controller to last time's plan?</summary>

Suppose an optimal feasible plan ends in a terminal set $\mathcal X_f$. Choose a local law $\kappa$ that respects state and input limits throughout that set and sends every point in it back into the set. With exact dynamics, fixed constraints and an undisturbed first step, the next measurement equals the old $x_1$. Dropping $u_0$ and appending $\kappa(x_N)$ constructs a feasible candidate of length $N$ from that measurement. This is the recursive-feasibility argument.

If the terminal cost also satisfies $V_f(f(x,\kappa(x)))-V_f(x)\le-\ell(x,\kappa(x))$ on the set, the candidate's cost is at most the old optimum less the first stage cost. The new optimum is no larger than this feasible candidate. A positive definite stage cost then gives a decrease away from the target. A disturbance can break the first equality in this argument. For the slider, $\kappa(x)=-x/2$ keeps the docking interval invariant. With this law the stage costs $5x^2/8$ and the terminal value drops by $3P_fx^2/8$. Thus $P_f\ge5/3$ suffices for this decrease proof, although the example with $P_f=1$ already has an invariant terminal interval.

</details>

For a soft upper limit write $Cx_k\le d+s_k$, $s_k\ge0$, and add $\rho s_k$ to the stage cost. The reported slack has the same units as $Cx_k$. Log the largest slack, the largest hard-bound residual and the solver status separately. In P05 the flight controller falls back to clipped LQR after a failed solve. That command respects the actuator bounds. Check the realized height to find out whether the vehicle stayed in its allowed interval.

<!-- present -->

## A dog on four feet and a humanoid on one

In a reduced lateral balance model with COM height $h$, the pressure-center command $p$ produces $\ddot y=(g/h)(y-p)$. Constrain $p$ to the supporting feet. A four-foot stance allows a wider range than a single humanoid foot. After a push, predict whether the available stance can brake the COM before it moves beyond support. In P05, change the support interval with the initial state held fixed. For stepping, the interval moves when the next foot lands.

<!-- end present -->

### How far can the support foot move the pressure?

The constant-height balance model in P05 separates two locations. The COM is where we summarize the body mass. The center of pressure is the ground location at which the net normal force acts. Ankle torque or a transfer of load between feet can move the latter before the body has moved very far. For positive lateral body velocity, putting the pressure center ahead of the COM produces braking acceleration. The available distance depends on which feet carry load. [@mit-legged]

<!-- present -->

### The same push with two support widths

<figure class="lecture-figure"><img src="images/support-width.png" alt="Two lateral COM traces for a 0.24 m/s initial velocity. Pressure is bounded to plus or minus ten centimetres and five centimetres respectively."><figcaption>The blue band is the allowed pressure interval in a fixed-support model. The narrow case runs out of pressure authority while the COM continues moving.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** Which case could recover if you gave it a longer horizon? Locate the 6.6 cm capture point in each band. In the narrow case no admissible fixed pressure can reverse the divergent component.

<!-- end discuss -->

### Predict recovery with one number

Set $\omega=\sqrt{g/h}$ and define $\xi=y+\dot y/\omega$. Differentiating and inserting $\ddot y=\omega^2(y-p)$ gives $\dot\xi=\omega(\xi-p)$. Holding pressure at $p=\xi(0)$ makes $\xi$ constant while the COM approaches that location. If $\xi$ is already beyond the outer edge, every allowed pressure leaves $\dot\xi$ pointing outward. A longer planning horizon cannot reverse that sign. The derivation assumes level ground, constant height and fixed support.

For $h=0.75$ m, $y=0$ and outward speed 0.24 m/s, $\xi$ is approximately 6.6 cm. It lies inside one support interval in the figure and outside the other. A stepping humanoid can move its support boundary. A Go2 changing from four-foot support to a diagonal stance also changes the feasible pressure region. Before running the G1 comparison, predict whether a controller with a fixed foot placement can exploit the same recovery mechanism as a stepping policy.

**A second MPC decision.** At a 40 ms control period, a 12-step horizon sees 0.48 s ahead. Only the first pressure command goes to the plant. If a foot lands late, shift the predicted contact transition to the measured landing time and solve again from the new state. Keeping the original transition time would let the optimizer request forces from a foot still in the air.

<!-- present -->

## Inspect G1 push recovery

Watch the G1 center of mass after the lateral push. Which part of the recovery requires a change of support? [Open the fixed-support MPC replay](../../experiments/control/?task=balance&controller=MPC).

<!-- end present -->

Hold Ctrl and right-drag during playback to start a live MuJoCo run from that frame. The browser replays the saved actuator commands after your push. Compare its response with the original recording on the next loop. This tests sensitivity to a disturbance while holding the command sequence fixed.

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="540" title="G1 fixed-support MPC after a lateral push" src="../../experiments/control/?task=balance&amp;controller=MPC&amp;embed=1"></iframe>

<!-- present -->

## Exercise and comparison

Compare MPC with LQR followed by clipping, using identical initial states, bounds, and simulation rates. Plot predicted versus realized motion and count constraint violations. Double the horizon while keeping the sample period fixed. At the same measured state, compare the first command and the peak predicted height.

<!-- end present -->

**Answer guide:** a longer horizon may anticipate braking earlier, but increases computation. It does not automatically improve a poor model or rescue an already infeasible state. The next lecture keeps the measure–plan–act loop and chooses the next input by evaluating sampled trajectories. [Lecture 8 · MPPI](../../modules/08-mppi/notes.md)
