A controller can bring the system back quickly, spend little input effort, or trade one objective against the other. Optimal control makes that choice explicit by assigning a cost to a motion. Linear quadratic regulation (LQR) is our first example where we can calculate both the best feedback law and the cost it achieves.

<!-- present -->

## From a control objective to an optimal policy

Start at a measured state $x_0$. Choose a sequence of actions to minimize a terminal cost plus the cost of each step, subject to the plant dynamics:
$$
\min_{u_0,\ldots,u_{N-1}}\ \ell_f(x_N)+\sum_{k=0}^{N-1}\ell_k(x_k,u_k),
\qquad x_{k+1}=f_k(x_k,u_k).
$$
Solving for one initial state gives a plan. Solving the remaining problem for every possible current state gives a **feedback policy** $u_k=\pi_k(x_k)$. What makes that possible with pencil and paper?

<!-- end present -->

For deterministic linear dynamics, unconstrained inputs and a quadratic cost, the minimum remaining cost is itself quadratic. This closure gives LQR its name and turns a family of optimization problems into a sequence of matrix operations. We will derive the policy before applying it to a nonlinear robot near equilibrium. [@mit-lqr]

<!-- present -->

## From a nonlinear plant to a regulation problem

Choose a steady state and input $(\bar x,\bar u)$ satisfying $f_d(\bar x,\bar u)=\bar x$. For ordinary state coordinates, write $\delta x=x-\bar x$ and $\delta u=u-\bar u$. Linearizing one sample gives $\delta x_{k+1}=A\delta x_k+B\delta u_k$. The regulator observes the current error each sample. It will produce a gain that can be reused for many initial errors.

<!-- end present -->

<!-- present -->

## Choose a state cost, an input cost and a deadline

The local model tells us how an input changes the next state. To choose among inputs, we still need to say how much a deviation matters and how much effort we will spend correcting it. Write $x=\delta x$ and $u=\delta u$ for departures from trim. Over $N$ samples choose the inputs that minimize
$$
J=\tfrac12 x_N^\top F x_N+\tfrac12\sum_{k=0}^{N-1}
(x_k^\top Qx_k+u_k^\top Ru_k).
$$
$Q$ prices state error along the trajectory, $R$ prices input effort relative to trim, and $F$ prices the final error. Use symmetric $Q,F\succeq0$ and $R\succ0$.

<!-- end present -->

A weight is easiest to choose in physical units. If 0.10 m of position error and 0.20 rad of orientation error should contribute equally, diagonal weights of $1/0.10^2$ and $1/0.20^2$ give each error a unit squared penalty. A larger input weight makes aggressive corrections more expensive.

<!-- present -->

## Bellman’s question · what is the best first action?

Suppose someone has already solved tomorrow’s problem and given us $V_{k+1}(y)$, the least cost remaining from any state $y$. To price one action today, add its immediate cost to the value at the state it reaches:
$$
V_k(x)=\min_u\{\ell_k(x,u)+V_{k+1}(f_k(x,u))\},\qquad V_N=\ell_f .
$$
The minimum is a **cost**. The action attaining it is the **policy** $\pi_k(x)$. The terminal cost gives us a place to start the backward calculation.

<!-- end present -->

Why can we replace a whole future trajectory by one number? Once the first action fixes the next state, any cheaper continuation from that state would make the original plan cheaper too. This is Bellman’s principle of optimality.

For example, if $x^+=x+u$, $x=1$ and one action remains with $Q=R=F=1$, doing nothing costs $1$ in total. Moving halfway costs $0.625$ now and $0.125$ at the terminal state. Today’s input effort buys a less expensive tomorrow. [Tedrake, Dynamic Programming](https://underactuated.mit.edu/dp.html)

The expression inside the minimum assigns a cost to a **state–action pair**. Take this particular action once, then act optimally. Later, in reinforcement learning, we will use the same one-step decomposition for expected return, often with rewards to maximize and a discount on future rewards. Here the known linear dynamics and quadratic cost let us compute the value backwards exactly.

<!-- present -->

## Work backward from the final sample

Bellman’s recursion needs a starting value. At the deadline there are no actions left, so the terminal penalty gives us that value exactly. For $x_{k+1}=Ax_k+Bu_k$, the minimum remaining cost is $V_k(x)=\tfrac12x^\top P_kx$. Start with $P_N=F$. At each earlier sample solve for a gain, then update the price of the state:
$$
(R+B^\top P_{k+1}B)K_k=B^\top P_{k+1}A,
$$
$$
P_k=Q+K_k^\top RK_k+(A-BK_k)^\top P_{k+1}(A-BK_k).
$$
At execution, measure the error and command $\bar u-K_k\delta x_k$.

<!-- end present -->

<details class="derivation">
<summary>Derive the recursion by completing the square in Bellman’s equation</summary>

At the last sample the terminal cost gives $P_N=F$. Suppose $P=P_{k+1}$ is known. Insert the transition into the one-step minimization:
$$
2V_k(x)=\min_u\big[x^\top Qx+u^\top Ru+(Ax+Bu)^\top P(Ax+Bu)\big].
$$
Collect the input terms using $H=R+B^\top PB$ and $G=B^\top PA$. Solve $HK=G$. Completing the square gives
$$
2V_k(x)=x^\top(Q+A^\top PA-G^\top K)x+
\min_u(u+Kx)^\top H(u+Kx).
$$
Since $H\succ0$, the final term reaches zero at $u=-Kx$. The remaining coefficient is $P_k$. Evaluating the stage cost and next value directly at that action gives the equivalent closed-loop update used in the lecture. The same argument works for time-varying $A_k,B_k$.

</details>

<details class="derivation">
<summary>Derive the same gain using dynamics constraints and costates</summary>

Treat every state and input as a decision variable while keeping $x_0$ fixed. Add $\sum_{k=0}^{N-1}\lambda_{k+1}^\top(Ax_k+Bu_k-x_{k+1})$ to $J$. Differentiating with respect to the terminal state, each interior state and each input gives
$$
\lambda_N=Fx_N,\qquad
\lambda_k=Qx_k+A^\top\lambda_{k+1},\qquad
0=Ru_k+B^\top\lambda_{k+1}.
$$
The costate measures the marginal cost of changing the state. Starting at the terminal condition, substitute $\lambda_{k+1}=P_{k+1}(Ax_k+Bu_k)$ into input stationarity. This gives $(R+B^\top P_{k+1}B)u_k=-B^\top P_{k+1}Ax_k$. Substituting $u_k=-K_kx_k$ into the costate equation leaves $\lambda_k=[Q+A^\top P_{k+1}(A-BK_k)]x_k$. Its bracket is precisely the preceding Riccati update. This route is also a first example of the dynamics multipliers used in trajectory optimization.

</details>

<!-- present -->

## Work two samples by hand

Let $x_{k+1}=x_k+u_k$, $N=2$ and $Q=R=F=1$. At the last action $K_1=1/2$ and $P_1=3/2$. One step earlier $K_0=3/5$ and $P_0=8/5$. Starting at $x_0=1$, the controller chooses $-0.6$, then $-0.2$. The state reaches $0.4$, then $0.2$. The first stage costs $0.68$. Bellman assigns the remaining motion $V_1(0.4)=0.12$, giving $V_0(1)=0.80$.

<!-- end present -->

<!-- present -->

## Read a feedback gain as a sensitivity

For $n$ state errors and $m$ actuators, $K$ has $m$ rows and $n$ columns. In $\delta u=-Ke$, row $i$ computes one actuator correction. Column $j$ tells how all actuators respond to a change in error $e_j$ while the other errors stay fixed.

For the normalized double integrator, the unit-weight continuous-time solution is $u=-p-\sqrt{3}\,v$. At $p=1$, moving away at $v=+1$ calls for $u=-2.73$. Returning at $v=-1$ calls for $u=+0.73$ to brake. [@mit-lqr]

<!-- end present -->

A physical gain entry has units of actuator command per unit of state error, for example N/m for a position column or N/(rad/s) for an angular-velocity column. Its sign also depends on the coordinate axes and the leading minus sign. The designer specifies the penalties $Q,R,F$. The Riccati solve then determines all entries of $K$ together from those penalties and the plant.

<!-- present -->

## What information is in the value matrix?

The matrix $P_k$ prices the future consequences of an error, including the effort needed to correct it. For $V=\tfrac12 x^\top P_k x$, the gradient is $P_kx$. With position and velocity as states, an off-diagonal entry can distinguish moving toward the target from moving away at the same position. Through $B^\top$, the gain uses the part of that future cost the input can influence. [@mit-lqr]

<!-- end present -->

<!-- present -->

### The same position error can have two different costs

<figure class="lecture-figure"><img src="images/value-contours.png" alt="Tilted cost contours in the position–velocity plane. At position error one, moving away crosses a higher contour than returning."><figcaption>Continuous double integrator with unit state and input weights. At position error 1, velocity +1 costs 2.73 to regulate. Velocity −1 costs 0.73. The cross marks the target.</figcaption></figure>

<!-- end present -->

For the normalized plant $\dot p=v,\ \dot v=u$, the continuous Riccati equation below gives $V(p,v)=\tfrac12[\sqrt{3}(p^2+v^2)+2pv]$. The mixed term explains the tilt of the contours. The optimal input is $u=-p-\sqrt{3}v$. With $p=1$ and $v=-1$, it already starts braking the return so the system can settle at the origin. Tedrake uses the double integrator to illustrate what the value gradient means for a system that can only accelerate. [@mit-lqr]

<!-- present -->

## Infinite-horizon regulation

For constant weights and dynamics, a long horizon approaches a stationary gain under stabilizability of $(A,B)$ and detectability of $(Q^{1/2},A)$. The stabilizing solution of the discrete algebraic Riccati equation satisfies
$$
P=Q+A^\top PA-A^\top PB(R+B^\top PB)^{-1}B^\top PA.
$$
In the scalar example $P^2-P-1=0$, giving $K\approx0.618$ and a closed-loop multiplier $1-K\approx0.382$. Check that each eigenvalue of the sampled closed-loop model $A-BK$ lies inside the unit circle.

<!-- end present -->

<details class="derivation">
<summary>Derive continuous-time LQR from the Hamilton–Jacobi–Bellman equation</summary>

Start instead with $\dot x=A_cx+B_cu$ and integrate $\ell=(x^\top Q_cx+u^\top R_cu)/2$ up to time $T$. For $V(x,t)=x^\top S(t)x/2$, dynamic programming over a short interval gives
$$
-\partial_t V=\min_u\{\ell+(Sx)^\top(A_cx+B_cu)\}.
$$
Differentiating in $u$ gives $R_cu+B_c^\top Sx=0$. Insert the minimizing action and match quadratic coefficients for every $x$:
$$
-\dot S=Q_c+A_c^\top S+SA_c-SB_cR_c^{-1}B_c^\top S,\qquad S(T)=F.
$$
Integrate backward for a finite horizon. Setting $\dot S=0$ gives the continuous algebraic Riccati equation. In the browser lab the derivatives describe a **sampled transition**, so apply the discrete recursion to those matrices. Tedrake works through the continuous-time value function and local feedback design. [@mit-lqr]

</details>

The original FORC lecture develops the backward pass, its steady-state limit and tracking along a feasible reference. Compare its closed-loop Riccati update with the completed-square form above. [Original FORC LQR slides](../../downloads/legacy-lqr.pdf) · [Tedrake’s LQR chapter](https://underactuated.mit.edu/lqr.html)

<!-- present -->

## Tune one trade-off at a time

1. Choose acceptable errors $s_j$ and actuator departures from trim $a_i$. Start with diagonal weights $Q_{jj}=1/s_j^2$ and $R_{ii}=1/a_i^2$. At its chosen scale each term contributes equally.
2. Pick one change. To price a position error twice as strongly, double its $Q$ entry. To penalize effort across all actuators, increase $R$. Solve for a new $K$.
3. Replay the **same** initial error. Compare settling time, peak command and time at an actuator limit. Choose the design that meets the physical task.

<!-- end present -->

For a finite deadline, $F$ prices the error left at that deadline. Tightening the terminal tolerance increases the corresponding terminal weight. A weight expresses a preference. To check a hard thrust limit, inspect both the requested and applied commands in the nonlinear rollout. When a command clips, the actual input differs from the one used in Bellman’s minimization.

<!-- present -->

## Check the feedback law before trusting it

Solve the Riccati equation for the chosen sample period. Check its residual, the poles of $A-BK$, and the input requested for a plausible error. Then roll out the nonlinear plant with actuator limits and disturbances. Multiplying $Q,R,F$ by the same positive number scales the value and leaves the finite-horizon gains unchanged. Changing their relative sizes changes the policy.

<!-- end present -->


<details class="derivation">
<summary>Why does the stationary value decrease along a closed-loop trajectory?</summary>

Write $A_K=A-BK$. At the stabilizing fixed point the backward update gives $P-A_K^\top P A_K=Q+K^\top RK$. Therefore
$$V(A_Kx)-V(x)=-\tfrac12(x^\top Qx+(Kx)^\top R(Kx)).$$
Summing these differences recovers the accumulated cost when the terminal value tends to zero. If the stage cost is only semidefinite, a zero one-step change can occur away from the origin. Detectability excludes an unstable mode that stays invisible to the state penalty. This identity applies to the nominal unconstrained linear loop. [@mit-lqr]

</details>

<!-- present -->

## First application · catch an upright cart-pole

Let $p$ be the cart position and $\theta$ the pole angle measured from upright, positive when the tip leans right. At rest over the origin, the reference state and cart force are zero. The local error is just
$$
e=(p,\theta,\dot p,\dot\theta)^\top,\qquad u=-Ke .
$$
One horizontal force must correct both errors. With the cart 15 cm right of center and the pole leaning a further 0.12 rad right, which way should the motor push first?

<!-- end present -->

Differentiate the simulator at upright with a 10 ms timestep. Here $A$ is $4\times4$ and $B$ is $4\times1$. Use $Q=\mathrm{diag}(15,50,2,3)$ and $R=0.1$. The stabilizing discrete Riccati solution gives $K\approx[-11.14,-73.81,-12.49,-16.75]$ for this state order and angle convention. From rest the first command is about **10.5 N to the right**. The cart initially moves farther from its target to catch the falling tip. Reversing the definition of positive pole angle changes the corresponding gain signs.

<!-- present -->

### Watch the cart catch the pole and return to center

<figure class="lecture-figure"><img src="images/upright-cart-response.png" alt="The cart initially moves right as the pole tips toward upright. The force reverses and both position and angle settle near zero."><figcaption>One nonlinear rollout of the four-state regulator. Read the three panels at the same time to see why cart position initially gets worse.</figcaption></figure>

[Run upright cart-pole LQR](../../experiments/control/?task=upright)

<!-- end present -->

Reset with the initial angle set to zero and the cart still 15 cm from center. Predict the first motor command using the same gain. Then try a small shove during recovery. This controller is designed to balance near upright. Swinging up from the hanging equilibrium requires a different nominal motion, which we will construct in trajectory optimization.

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Balance an upright cart-pole with LQR" src="../../experiments/control/?task=upright&amp;embed=1"></iframe>

<!-- present -->

## When the configuration lives on a manifold

On the cart we could subtract two nearby states. For a spatial orientation, first choose a way to apply a small displacement, $x=\bar x\oplus e$, and to measure it back, $e=x\ominus\bar x$. Linearize the **next error** in these coordinates:
$$
e^+=f_d(\bar x\oplus e,\bar u+\delta u)\ominus f_d(\bar x,\bar u)
\ \approx\ Ae+B\delta u .
$$
The Riccati recursion now acts on the tangent vector $e$. At runtime use the same difference convention to compute $\bar u-Ke$.

<!-- end present -->

A configuration manifold is a space that looks Euclidean near each pose. A hinge angle, for example, wraps around a circle even though a small change is a single signed number. A floating body's orientation lies on the three-dimensional rotation group $SO(3)$. Storing it as four quaternion numbers changes how we calculate an error and take derivatives. It leaves the number of independent angular displacements at three. At a stationary reference we append the measured velocity error to the pose error. For a moving reference, express velocities in compatible frames first.

<!-- present -->

## How far apart are two orientations?

A free rigid body has six pose coordinates locally. MuJoCo stores position and a unit quaternion $(w,x,y,z)$ in seven numbers. Orientations $q$ and $-q$ are identical. Subtracting those arrays at the same physical pose can give a difference of length two. For feedback, use the **rotation that carries the reference orientation into the measured one**, expressed as an axis times an angle in radians.

<!-- end present -->

For body-to-world quaternion orientations, compute the relative rotation $q_e=q_r^{-1}\otimes q_m$ and use its shortest rotation vector $\phi$. For free-body regulation about rest, the complete error is $e=(\delta p,\phi,\delta v,\delta\omega)$, with three components in each group.

For a level reference at yaw $179^\circ$ and a measured yaw of $-179^\circ$, the shortest error is $+2^\circ$ about the reference $z$ axis. This is also the answer if the sensor flips the signs of all four quaternion components. The convention here is measured minus reference in local coordinates, so the control correction uses a minus sign.

<details class="derivation">
<summary>Construct the rotation error, then differentiate a sampled step</summary>

Let the unit quaternions $q_r,q_m$ rotate body coordinates into world coordinates. Form the relative quaternion $q_e=q_r^{-1}\otimes q_m=(w,\mathbf v)$. Choose its sign so that $w\ge0$. The rotation vector in the reference frame is
$$
\phi =
2\,\operatorname{atan2}(\|\mathbf v\|,w)\,
\frac{\mathbf v}{\|\mathbf v\|}.
$$
At identity use the limit $\phi\approx2\mathbf v$. The opposite multiplication order expresses the relative rotation in world coordinates. At a half turn either sign of the axis describes the same shortest rotation, so a single smooth error chart cannot cover all orientations. Three simultaneous components of $\phi$ describe **one** rotation and differ from three sequential Euler angles.

Write $x\oplus e$ for applying a tangent perturbation, and $y\ominus \bar y$ for measuring the result relative to the nominal output. Let $f_d$ advance one timestep and $\bar y=f_d(\bar x,\bar u)$. Column $i$ of the sampled Jacobian is the derivative at zero of
$$
h\longmapsto f_d(\bar x\oplus h e_i,\bar u)\ominus\bar y .
$$
A centered difference uses $[g(+h)-g(-h)]/(2h)$ for this map $g$. Input columns perturb $\bar u$ in the same way. Use quaternion-aware integration for each input pose perturbation and the **same nominal next state** for both output differences. Independently perturbing four quaternion entries introduces a redundant radial direction. For one free body without actuator activation the state Jacobian is $12\times12$ and the input Jacobian has twelve rows.

In MuJoCo, use <code>mj_integratePos</code> to apply a pose offset and <code>mj_differentiatePos</code> with interval 1 to recover the pose difference. For a free joint, translation and linear velocity use world axes, while angular velocity uses body axes. The hover reference has zero velocity. For a rotating reference, compare angular velocities expressed in a common frame. Tedrake develops LQR on a local approximation to nonlinear dynamics. MuJoCo documents the discrete tangent-space Jacobians used in the lab. [@mit-lqr] [MuJoCo transition derivatives](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mjd-transitionfd)

</details>

<!-- present -->

## Second application · return the X2 to a six-DOF hover

Each rotor pushes along the vehicle’s body $z$ axis. Let $R$ map body axes to world axes, $p$ be the center-of-mass position, and $\omega$ the body angular velocity. With rotor thrusts $u_i$ and body inertia $I$, the rigid-body equations in free flight, neglecting drag, are

$$
m\ddot p = R e_3 \sum_{i=1}^{4} u_i - mg e_3,\qquad
I\dot\omega + \omega\times(I\omega) = \tau_B(u).
$$

Here $e_3=(0,0,1)^\top$, and $\tau_B$ is the net moment from the rotor lever arms and reaction torques. At level hover one metre above the ground, the four thrusts balance gravity at **3.25 N each** and their moments cancel. To accelerate sideways the X2 must tilt, which redirects some of its lift horizontally.

<!-- end present -->

At release the world displacement is $(0.15,-0.10,0.12)$ m and the rotation vector relative to the target is $(0.12,0.20,-0.15)$ rad. The simulated body is initially at rest. The first six entries of $e=(\delta p,\phi,\delta v,\delta\omega)$ therefore contain the disturbance, and the last six are zero. On the next sample, linear and angular velocities also contribute to the command.

<!-- present -->

### How can four thrusts correct six pose errors?

Collective thrust changes vertical acceleration. Differences between left and right rotors produce roll torque, front and rear produce pitch torque, and opposing rotor reaction torques produce yaw torque. Around level hover at heading zero, small tilts couple attitude to horizontal acceleration:
$$
\delta\ddot x\simeq g\phi_y,\qquad \delta\ddot y\simeq-g\phi_x,\qquad
\delta\ddot z\simeq \frac{\sum_i\delta u_i}{m}.
$$
The gain can command a tilt to change horizontal velocity, then reverse it to brake.

<!-- end present -->

<details class="application-detail">
<summary>Read the roll, pitch and yaw moments from the rotor layout</summary>

In the X2 body frame, rotors 1 and 2 lie behind the center at $x=-0.14$ m. Rotors 3 and 4 lie in front at $x=+0.14$ m.

A vertical site force produces moments $\tau_x=y_i u_i$ and $\tau_y=-x_i u_i$. Increasing each rear thrust by 0.5 N and decreasing each front thrust by 0.5 N preserves total lift and adds 0.28 N m of pitch moment. The X2’s yaw coefficients alternate signs in rotor order, so differential thrust can also control heading. Linearize one 10 ms MuJoCo step at trim to get $A$ of size $12\times12$ and $B$ of size $12\times4$. Repeated steps let a rotor affect attitude, then horizontal velocity, then position.

</details>

<!-- present -->

### Work the first control sample

With the baseline weights, $K$ is $4\times12$. Its altitude column is approximately $(9.40,9.40,9.40,9.40)^\top$ N/m. Being 0.12 m high reduces each requested thrust by $9.40(0.12)=1.13$ N. The other five pose errors add differential corrections.

| Thrust in N | Rotor 1 | Rotor 2 | Rotor 3 | Rotor 4 |
|---|---:|---:|---:|---:|
| Requested, $\bar u-Ke$ | 0.34 | −2.86 | 2.82 | 8.19 |
| Applied, limited to 0–13 N | 0.34 | 0.00 | 2.82 | 8.19 |

<!-- end present -->

For rotor 2, the first six gain entries are approximately $(5.70,-5.80,9.40,\ 12.82,12.64,3.47)$. Taking their dot product with the six initial pose errors gives $6.11$ N. The first requested thrust is therefore $3.25-6.11=-2.86$ N. This rotor can only push, so it delivers zero.

Pause and reset the live example below to inspect this instant. The first calculation uses only pose columns. Every subsequent 10 ms step uses the newly measured pose **and** velocity. The baseline uses $Q=\mathrm{diag}(20,20,40,\ 10,10,5,\ 2,2,4,\ 1,1,1)$ in the twelve-coordinate order given above and $R=0.1I_4$. Each diagonal entry of $R$ prices a rotor’s departure from hover thrust.

<!-- present -->

### Read the six errors together

<figure class="lecture-figure"><img src="images/six-axis-hover.png" alt="Three position traces and three rotation-vector traces of the same coupled release, all returning toward zero."><figcaption>Baseline gain, one release, heading zero. Each panel has its own units. Look for the attitude reversal while the X2 is still displaced horizontally.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** When the pitch component of the rotation error first crosses zero, what can you infer about the world-x position and velocity? Which sign of pitch would brake motion toward positive x?

<!-- end discuss -->

<!-- present -->

## Tune the same six-DOF recovery

Keep the release, $Q$, trim and thrust limits fixed. Increase only the rotor effort penalty, recompute $K$ and replay. Which gain would you choose if avoiding rotor saturation mattered more than the last third of a second?

| Six-second MuJoCo rollout | $R=0.1I_4$ | $R=0.8I_4$ |
|---|---:|---:|
| Peak applied rotor thrust | 8.19 N | 5.44 N |
| Samples with any rotor clipped | 3 of 600 | 0 of 600 |
| All six pose errors settled | 1.77 s | 2.11 s |

[Run the six-DOF hover experiment](../../experiments/control/?task=hover)

<!-- end present -->

Settling here is the first sample after which every position component stays within 1 cm and every rotation-vector component stays within 0.01 rad for the rest of the rollout. Open **Experiment controls**, pause with Space, and reset. Compare **Requested thrust** with **Applied thrust**. Switch **Rotor effort weight** to $0.8I$ to reset to the same release with the second gain. Resume and follow a position or rotation component in the trace. The [Python practice](../../practices/p04-lqr/hover.ipynb) computes the same comparison from the simulated time histories.

To test the coordinate convention, change the target heading to 90° and keep the world displacement fixed. Position readouts use world axes and the rotation vector uses the target frame. The browser rotates world displacement and linear velocity into that heading frame before applying the level-hover gain. Drag to orbit, Ctrl + right-drag to apply a force, or Ctrl + left-drag to apply a torque.

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Test hover recovery" src="../../experiments/control/?task=hover&amp;embed=1"></iframe>

<!-- present -->

## Final application · balance G1 on its left foot

<figure class="lecture-figure"><img src="images/g1-single-support.png" alt="The G1 humanoid stands on its left foot with its right knee lifted and arms extended. A lateral push produces a short center-of-mass excursion."><figcaption>The free-floating Menagerie G1 in its reference pose. A 15 N lateral push on the pelvis lasts 0.10 s. The lateral center of mass moves 3.9 mm at its peak.</figcaption></figure>

<!-- end present -->

At hover, thrust balances weight. In single support, the foot also has to supply a feasible contact force. Before computing a gain, choose a feasible single-support equilibrium. Bend the supporting knee slightly, raise the right knee and spread the arms. Adjust the stance leg until the left sole is level and the vertical projection of the whole-body center of mass lies over the supporting foot. Solve for the contact compression and steady actuator inputs that balance gravity. A one-step rollout from this pose is a check on the trim. Gravity and the ground reaction still act when the feedback error is zero. [@mit-legged]

<!-- present -->

### Hold the pose through a sideways push

The pelvis is free. The left foot transmits the ground reaction, and the controller changes the joint commands to keep the floating body balanced. The same law $u=\bar u-Ke$ now uses 35 local pose coordinates, 35 velocities and 29 actuator commands. Which assumption in the linearization would fail if the supporting foot tipped?

[Run G1 single-leg balance](../../experiments/control/?task=stance)

<!-- end present -->

The simulator starts in single support and applies the illustrated push one second after reset. Watch the lateral center-of-mass displacement and the clearance under the raised right foot. In the eight-second reference rollout, only the left foot touches the ground, the right sole stays at least 18.3 cm clear, and the final lateral error is 0.45 mm. After the first recovery, use **Push +y** to repeat the pulse or Ctrl + right-drag to choose a direction.

The linearization includes the loaded contacts at the reference pose. The controller recomputes all 29 commands every 2 ms, with 12 leg torques and 17 upper-body servo targets clipped to their respective limits. A disturbance that unloads the stance foot changes the dynamics. Deciding when and where to take a recovery step is a planning problem for the later lectures. [@mit-legged]

<iframe allowfullscreen loading="lazy" class="lecture-experiment" height="740" title="Keep G1 balanced on its left foot" src="../../experiments/control/?task=stance&amp;embed=1"></iframe>

<!-- present -->

## Where should we linearize during a swing-up?

Return to the cart-pole. At upright, a fixed state and zero force define the trim. Halfway through a swing, the pole can pass through horizontal with considerable angular velocity. If the cart and pole are exactly on the desired swing at that instant, the tracking error should be zero. Which state and force would you use as the reference for the **next** sample?

<!-- end present -->

To follow a supplied motion, move the reference at every sample. Linearize at each nominal state and force and use the finite-horizon Riccati recursion to compute a gain for each time. This leaves one design question open. Starting from rest with the pole hanging down, which sequence of cart forces produces a swing worth tracking? [Lecture 6 · Trajectory optimization](../../modules/07-trajectory-optimization/notes.md)
