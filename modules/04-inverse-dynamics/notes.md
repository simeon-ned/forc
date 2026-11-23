A desired acceleration becomes a force command through the model. Feedback corrects deviations, and a disturbance bound tells us how much correction to reserve.

<!-- present -->

## Compensation as a model-based feedforward term

Consider a fully actuated robot without contact:
$$M(q)\dot v+c(q,v)=u+\tau_{\rm passive}.$$
Here $u$ means generalized motor force, which equals ctrl only in our unit-gear direct-drive teaching model. Gravity compensation adds the gravity contribution to a feedback controller. Bias compensation adds all of $c(q,v)$, including velocity-dependent terms.

<!-- end present -->

At zero velocity, c is the gravity bias for a conventional mechanical model. With nonzero velocity, it is generally not just gravity. If damping is already a passive force in the simulator, include it explicitly in any exact cancellation argument.

<!-- present -->

## Computed torque

Gravity compensation can hold a stationary pose. A moving reference also calls for acceleration, so we first design an acceleration command and then compute the torque that realizes it. For hinge coordinates with $e=q-q^\star$, define
$$a^\star=\ddot q^\star-K_d(v-v^\star)-K_pe.$$
Then request
$$u=M(q)a^\star+c(q,v)-\tau_{\rm passive}.$$
If the model is exact and the actuator realizes this force without saturation, the error obeys $\ddot e+K_d\dot e+K_pe=0$. The apparent decoupling comes from canceling the coupled dynamics, not from assuming the mass matrix is diagonal.

<!-- end present -->

<details class="derivation">
<summary>How does model mismatch enter the tracking error?</summary>

Group the bias and passive force as $h=c-\tau_{\rm passive}$, so the plant obeys $M\ddot q+h=u$. The controller uses estimates and requests $\hat M a^\star+\hat h$. Let $d$ collect external torque and the difference between delivered and requested torque. Substitution gives
$$
M(\ddot q-a^\star)=(\hat M-M)a^\star+(\hat h-h)+d.
$$
Since $\ddot q-a^\star=\ddot e+K_d\dot e+K_pe$, multiplying by $M^{-1}$ gives the disturbance driving the nominal error dynamics. Siciliano et al. §7.6 connects forward and inverse dynamics, and chapter 8 uses the inverse model for motion control. [@siciliano]

An inertia error is most visible during large commanded accelerations. A gravity error can persist even at rest.

</details>

Underactuated robots cannot realize an arbitrary generalized force. With $u=B(q)\eta$, solve an allocation problem or redesign the desired acceleration. A floating-base robot with no contact cannot independently command its base acceleration and every joint acceleration.

<!-- present -->

## What uncertainty can feedback tolerate?

Computed torque cancels the dynamics represented in the controller. A payload change leaves a residual that the feedback must reject. To assess robustness, specify which mass, friction, external force or sensor error can vary, and what performance you require across that set. For an additive matched torque error with a known bound, a feedback margin can keep tracking errors within a chosen band. A motor limit restricts the margin you can actually deliver.

<!-- end present -->


<details class="derivation">
<summary>Derive a rejection condition for a bounded matched disturbance</summary>

Take the scalar error dynamics $I\ddot e=u+d$ with known constant $I>0$, and $|d|\le D$. Set $s=\dot e+\lambda e$ with $\lambda>0$. Choosing $u=-I\lambda\dot e-ks-\rho\,\mathrm{sign}(s)$ gives, for $s\ne0$,
$$\frac{d}{dt}\tfrac12 I s^2=-ks^2-\rho |s|+sd\le-ks^2-(\rho-D)|s|.$$
With $k>0$ and $\rho>D$ the distance to the surface decreases. On the surface the error obeys $\dot e=-\lambda e$. Smoothing the sign and sampling the control introduce a band near zero, and saturation can invalidate the inequality. Slotine and Li chapter 7 develops the switching argument. [@slotine]

</details>

<!-- present -->

### A bound on disturbance rejection

For one joint write $I\ddot e+k_d\dot e+k_pe=d$ with constant residual torque $d$. At rest, $e=d/k_p$. With $|d|\leq 1$ N m and $k_p=20$ N m/rad, the static error is at most 0.05 rad while the motor remains unsaturated. The transient still depends on inertia and damping.

<!-- end present -->

This is one concrete robustness claim with a disturbance model, a performance measure and an operating condition. A time-varying residual needs a different argument. In P03, add a payload, then repeat with a lower torque limit. Compare holding error after settling with the fraction of time spent at the limit. Consult Siciliano §8.5.2 and Lynch and Park's torque-input motion control chapter for the coupled-arm version. The self-study collection develops sliding-mode and adaptive alternatives. [@siciliano] [@lynch-park]

<!-- present -->

## Worked pendulum

For $I\ddot q+b\dot q+mg\ell\sin q=u$, the bias is $mg\ell\sin q$ and the passive force is $-b\dot q$. The computed-torque command becomes
$$u=I(-k_pe-k_d\dot e)+mg\ell\sin q+b\dot q$$
for a fixed target. The positive damping-cancellation term is easy to get wrong. Without it, physical damping remains in the closed loop; that may be useful, but the claimed error equation must change.

<!-- end present -->

If the true inertia is twice the model inertia, the cancellation is imperfect. Run the model-mismatch experiment before presenting exact-model behavior as robustness.

### What changes when someone adds a payload?

Take a point mass at the end of a light 0.5 m link. Its motor must raise it from rest to 45° from the downward vertical. Design the controller for 1 kg, with $k_p=16$ s⁻² and $k_d=8$ s⁻¹. The design inertia is $0.25$ kg m². At release, gravity contributes zero torque, so the motor requests $0.25(16)(\pi/4)=3.14$ N m. The nominal acceleration is $12.57$ rad/s². Replacing the mass by 1.5 kg changes the acceleration to $8.38$ rad/s² under exactly the same command. In this example the motor can supply every torque requested.

<!-- present -->

### Holding a heavier link

<figure class="lecture-figure"><img src="images/payload.png" alt="Angle and motor torque for a 1 kg link-end mass and a 1.5 kg actual mass using identical computed-torque gains."><figcaption>The dotted line marks 45°. With the heavier payload the controller settles below target. The traces use continuous dynamics, zero friction and no torque saturation.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** Why does the joint stop moving before it gets to 45°? A persistent angle error supplies the torque omitted by the nominal gravity model. Ask what an inertia-only error would change.

<!-- end discuss -->

At the desired resting pose the nominal gravity command is $4.905\sin(\pi/4)=3.47$ N m. The heavier link needs $5.20$ N m. A static angle error supplies the missing feedback effort. For this example the actual equilibrium satisfies $4(\pi/4-q)=2.4525\sin q$. This equation predicts a final angle of about 28°, a quantity you can check directly against the plot. If only the inertia changed while gravity compensation remained exact, the transient could slow without this static offset.

<!-- present -->

## MuJoCo force queries

After mj_forward, retrieve c from qfrc_bias and the passive force from qfrc_passive. Use [mj_fullM](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-fullm) to materialize the dense mass matrix when needed for these small examples.

<!-- end present -->

[mj_inverse](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-inverse) answers a related query after qacc is set. With constraints and passive forces present, interpreting its result requires the documented decomposition. It is not automatically an actuator command.

### Test inverse dynamics with a forward query

For the fully actuated, contact-free P03 arm, fix a joint configuration and velocity and request an acceleration such as $(1,-2,0,0,0,0)$ rad/s². Construct the motor command from the same model, apply it at the same state, and ask the forward dynamics for the resulting acceleration. This round trip tests the ordering of coordinates, the signs of forces and the actuator transmission in one experiment.

~~~python
import mujoco
import numpy as np
from forc.scenes import load_robot, torque_actuators
from forc.numerics import dense_mass

model = load_robot("universal_robots_ur5e")
torque_actuators(model)
data = mujoco.MjData(model)
data.qpos[:] = model.key("home").qpos
data.qvel[:2] = [0.2, -0.1]
mujoco.mj_forward(model, data)
desired = np.array([1., -2., 0., 0., 0., 0.])
data.ctrl[:] = dense_mass(model, data) @ desired + data.qfrc_bias - data.qfrc_passive
mujoco.mj_forward(model, data)
print(data.qacc, desired)
~~~

The two arrays should agree to numerical precision for this state and these unit-gear motors. Change one torque by a known amount and predict which accelerations will change using $M^{-1}\Delta\tau$. On a coupled arm, a torque change at one joint can alter several joint accelerations. This is a more informative check on the mass matrix than inspecting its diagonal entries. [@mujoco-computation]

<!-- present -->

## Exercise and practice

Practice 3 compares PD, PD with gravity compensation, and computed torque on one UR5e reach. Reduce the torque limit and inspect the tracking error. Then specify a tool pose and use the seventh joint of a Franka Panda to change posture while holding that pose. [Open the torque-control practice](../../practices/p03-manipulator/).

<!-- end present -->

**Check:** Why can adding exact gravity compensation worsen an experiment? Possible causes include a wrong sign, wrong frame, double-counted compensation, stale bias data, or actuator saturation. Compensation also consumes some of the available motor force. Diagnose these before changing the feedback gains.
