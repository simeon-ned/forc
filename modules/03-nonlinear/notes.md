How far from a reference can we trust a linear prediction? Start with the nonlinear equations and decide which conclusions survive the approximation.

<!-- present -->

## Equilibria and reference motions

A smooth plant obeys $\dot x=f(x,u)$. At a steady operating point $(\bar x,\bar u)$ verify $f(\bar x,\bar u)=0$. For a moving reference, verify $\dot{\bar x}=f(\bar x,\bar u)$. The question is how small changes in state or input alter the motion from there.

<!-- end present -->

<!-- present -->

## Build a local model

Once the chosen reference satisfies the dynamics, the remaining question is what happens to a nearby motion. Define $e=x-\bar x$ and $w=u-\bar u$ in local coordinates. Evaluate $A=\partial_x f$ and $B=\partial_u f$ along the reference. Over a small neighborhood $\dot e\approx Ae+Bw$. For a sampled plant differentiate its one-step map instead. Along a moving reference both matrices can change at every sample.

<!-- end present -->


<details class="derivation">
<summary>Where does the approximation error go?</summary>

Taylor-expand $f(\bar x+e,\bar u+w)$ and subtract $\dot{\bar x}$. If the second derivatives are bounded locally, then
$$\dot e=f(\bar x,\bar u)-\dot{\bar x}+Ae+Bw+O\big((\|e\|+\|w\|)^2\big).$$
An infeasible reference leaves a constant residual even when $e=w=0$. At a feasible reference, halving a directional perturbation should roughly quarter the first-order prediction residual in a smooth region. A contact switch can invalidate that smoothness assumption. Slotine and Li §3.3 develops the local stability argument. [@slotine]

</details>

<!-- present -->

## Predict stability, then test its range

At an autonomous equilibrium, strictly negative real parts for all eigenvalues of $A$ imply local asymptotic stability. A positive real part implies instability. Eigenvalues on the imaginary axis can leave the question open. For example $\dot x=-x^3$ and $\dot x=x^3$ both linearize to zero at the origin, yet have opposite behavior. Inspect a phase portrait or an energy function when the linear test is inconclusive.

<!-- end present -->

<!-- present -->

## Validate a linearization with one experiment

The eigenvalues describe the linear model. To see how closely that model predicts the robot, choose one state direction and one input direction. Perturb the nonlinear system by a small amount, predict the change with the Jacobians, and compare after one sample. Repeat at half the amplitude. A reliable one-step prediction can still accumulate visible phase or tracking error over a long rollout. Report both horizons.

<!-- end present -->

For angles, subtract the reference with the same wrap convention used by the controller. A unit quaternion represents three local rotation coordinates. Perturb in those coordinates before differencing. The [LQR lecture](../../modules/05-lqr/notes.md) works through a quaternion sign change and the input and output coordinates of a sampled Jacobian. Keep the integration step fixed while varying perturbation size, then repeat at a finer step to check whether the error came from integration or from the local model.

<!-- present -->

## Application: two equilibria of a pendulum

Measure the angle $q$ from the downward vertical. For a pendulum of COM distance $l$ and pivot inertia $I$, $I\ddot q=u-mgl\sin q$. At zero torque the equilibrium conditions are $v=0$ and $\sin q=0$. The hanging and inverted configurations both satisfy them. A release from a small displacement reveals which equilibrium restores the pendulum.

<!-- end present -->



<!-- present -->

## Read a phase portrait

Put angle on the horizontal axis and angular velocity on the vertical axis. Each arrow is $(v,(u-mgl\sin q)/I)$. At a turning point its horizontal component vanishes. With zero damping, contours of $E=Iv^2/2+mgl(1-\cos q)$ separate oscillations from rotations at the energy of the upright equilibrium. Add viscous damping and the trajectories cross to lower energy contours.

<!-- end present -->



<!-- present -->

## Phase portrait of the pendulum

<figure class="lecture-figure"><img src="images/phase.png" alt="Energy contours and direction of motion for an undamped unit-length pendulum."><figcaption>Energy contours and direction of motion for an undamped unit-length pendulum.</figcaption></figure>

<!-- end present -->
<!-- present -->

## Make a local prediction

Write $q=q_*+\delta q$. Near a fixed equilibrium the perturbation acceleration is $(\delta u-mgl\cos(q_*)\delta q)/I$. For the same positive angle error, the restoring term changes sign between bottom and top. If you also linearize about a moving reference, subtract its nominal state and input at each time.

<!-- end present -->



<!-- present -->

## Release experiment

In P02 run the nonlinear pendulum section twice, first at a small angle and then near horizontal. Overlay the angle histories over the same physical duration. Predict the period from the hanging linearization. Compare peak angle, time of the first zero crossing, and units. The larger swing spends more time near its turning points.

<!-- end present -->



<!-- present -->

### When does the small-angle model lose time?

<figure class="lecture-figure"><img src="images/two-releases.png" alt="Angle versus time for the linear and nonlinear pendulum after five-degree and ninety-degree releases."><figcaption>The 5° curves nearly coincide. After a 90° release the linear pendulum crosses the bottom earlier. Both models use the same length, gravity and initial velocity.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** At 90°, which pendulum should reach the bottom first? The linear restoring term uses the angle in radians. At horizontal its magnitude exceeds the sine term, so the linear model leads.

<!-- end discuss -->

### Estimate the error before simulating

The approximation enters through one term. For a unit-length point pendulum the acceleration from gravity is $-g\sin q$. Near the bottom the linear prediction uses $-gq$, with the angle measured in radians. At 5° the ratio $\sin(q)/q$ is 0.999. At 90° it is about 0.637. The large-angle linear model therefore overestimates the initial restoring acceleration. Once released, it accumulates a timing error even with an accurate numerical integrator. Reducing the integration step is a good test for numerical error. It cannot repair this particular model error.

<!-- present -->

### What changes at the top?

Add viscous friction $b>0$. At the bottom the characteristic polynomial is $s^2+(b/I)s+mgl/I$. At the top it is $s^2+(b/I)s-mgl/I$. The negative constant gives one positive real root at the top. A small displacement grows even while friction removes mechanical energy.

<!-- end present -->

To reconcile those observations, inspect the potential energy on either side of the upright pose. Falling away lowers potential energy. Energy dissipation alone therefore cannot establish that the upright pose attracts nearby trajectories. With zero damping the bottom is a different instructive case. Its two imaginary linear eigenvalues leave the usual strict linearization test inconclusive. Here the nonlinear energy contours supply the missing argument for bounded nearby oscillations.

**Try it on paper.** At $q=\pi-0.01$, $v=0$, and zero input, which way does the bob initially move? Since $\sin(\pi-0.01)>0$, acceleration is negative. The angle decreases and the distance from upright grows. This sign check is a quick way to catch an inverted convention before reusing a balance controller. For phase-plane construction and the local stability test, read Slotine and Li §§2.1 and 3.3. [@slotine]

<!-- present -->

## From a pendulum to hover

A quadrotor at rest needs upward thrust equal to its weight. Linearizing at zero thrust would predict motion around a falling vehicle. Verify the nominal acceleration first, then perturb position, orientation, velocity and rotor commands individually. P04 uses a three-component local rotation error for the quaternion. Revisit the phase-plane and Lyapunov exercises in the [self-study collection](../../self-study/).

<!-- end present -->
