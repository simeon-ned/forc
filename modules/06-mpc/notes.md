<!-- present -->

## Planning repeatedly

Model predictive control solves a finite-horizon problem from the latest measured state, applies the first input, then solves again. Prediction makes constraints visible before they become active. Replanning provides feedback when the measured trajectory differs from the prediction.

<!-- end present -->

For a linear model,
$$\min_{x_{0:N},u_{0:N-1}}
x_N^\top P_fx_N+\sum_{k=0}^{N-1}(x_k^\top Qx_k+u_k^\top Ru_k)$$
subject to $x_0=\hat x$, $x_{k+1}=Ax_k+Bu_k$, input bounds, and optional state inequalities. With positive semidefinite state costs, positive definite input cost, and linear constraints, this is a convex quadratic program.

<!-- present -->

## Condensing and implementation

Each new measurement starts another optimization. To see what the solver must choose at each update, consider a small linear model. Eliminate the predicted states by repeated substitution and optimize only the control sequence. A general constrained solver can demonstrate the idea, though specialized QP solvers are preferable for larger real-time systems. Shift the previous solution to warm-start the next solve. Report solve-time distributions rather than only an average.

<!-- end present -->


<details class="derivation">
<summary>Eliminate the predicted states in a two-step problem</summary>

For fixed measurement $\hat x$, substitute the first transition into the second:
$$x_1=A\hat x+Bu_0,\qquad x_2=A^2\hat x+ABu_0+Bu_1.$$
Stack these as $X=S_x\hat x+S_uU$ with $U=(u_0,u_1)$. Substitution into a quadratic objective gives input Hessian $S_u^\top\bar Q S_u+\bar R$ for the half-scaled cost. A state bound $CX\le d$ becomes $CS_uU\le d-CS_x\hat x$. The measurement changes the linear term and bounds at each solve. Tedrake's trajectory optimization chapter compares eliminating states with keeping them as decision variables. [@mit-trajopt]

</details>

<!-- present -->

## Worked stopping-distance example

A cart moves at 2 m/s toward a wall 1 m away. Maximum braking acceleration is 1 m/s$^2$. Even with instantaneous control, its stopping distance is $v^2/(2a)=2$ m. An optimizer cannot create a feasible collision-free trajectory from this state. Increasing the wall penalty does not change the physical limit.

<!-- end present -->

This distinction matters in controller reports: infeasibility can mean the state is already unrecoverable, the horizon is too short, the terminal condition is too strict, or the numerical solver failed. Log solver status and constraint residuals to distinguish them.

<!-- present -->

## Feasibility and safety

If the cart is already inside its stopping distance, changing the solver cannot make a collision-free stop feasible. We must decide how the controller should report or handle that conflict. Soft constraints add penalized slack and can keep a numerical problem solvable. They also permit the modeled violation. Never label a softened collision constraint as a guarantee of collision avoidance. Terminal costs and invariant terminal sets can support stability and recursive-feasibility results under stated assumptions; a finite horizon by itself does not provide those results.

<!-- end present -->

If a solve fails, use a declared fallback that respects actuator limits and terminate when the safe operating envelope is lost. Reusing an arbitrary stale command is not a general safe fallback.

<!-- present -->

## Exercise and comparison

Compare MPC with LQR followed by clipping, using identical initial states, bounds, and simulation rates. Plot predicted versus realized motion and count constraint violations. Explain what changes when the horizon doubles.

<!-- end present -->

**Answer guide:** a longer horizon may anticipate braking earlier, but increases computation. It does not automatically improve a poor model or rescue an already infeasible state. See the trajectory-optimization notes for related finite-horizon formulations [@mit-trajopt].


The practice solves a constrained vertical-flight problem. Position and velocity form a double-integrator state around hover. Input is acceleration relative to gravity, with bounds derived from thrust and mass. This is explicitly a one-axis quadrotor model. The full attitude/thrust model from Practice 4 becomes the take-home extension.

<!-- present -->

## Application: two plans for the same takeoff

<figure class="lecture-figure"><img src="images/planning-windows.png" alt="Realized pelvis height and predictions from two consecutive G1 planning windows."><figcaption>Each solve predicts 50 control intervals. Shading marks the 10 intervals committed from the first window before the second plan begins. Both dashed traces are saved solver predictions.</figcaption></figure>

<!-- end present -->

At 20 ms per interval, the two solves start 0.2 s apart and their predictions overlap for 0.8 s. Choose a future instant in that overlap, for example 2.4 s. There can be two predictions and one realized height for that instant. To judge a prediction, name the time at which it was made. The solver uses a moving reference through the flip. Its local trajectory improvement is the iLQR method developed in lecture 7. Here the important design decision is how often to commit controls and replan. [@g1-flip]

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
