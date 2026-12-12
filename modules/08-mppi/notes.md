<!-- present -->

## Optimizing with rollouts

A derivative-free predictive controller can evaluate many candidate input sequences by simulation. Start with a nominal sequence $U=(u_0,\ldots,u_{N-1})$. Sample perturbations $\epsilon^{(i)}$, roll out $U+\epsilon^{(i)}$, and score each trajectory with $S_i$.

<!-- end present -->

A common weighted update uses
$$w_i=\frac{\exp(-(S_i-\min_j S_j)/\lambda)}
{\sum_j\exp(-(S_j-\min_\ell S_\ell)/\lambda)},\qquad
U\leftarrow U+\sum_iw_i\epsilon^{(i)}.$$
Subtracting the smallest score improves numerical stability without changing normalized weights. A small temperature $\lambda$ concentrates weight on a few candidates. A large temperature averages broadly and may barely improve the plan.


<details class="derivation">
<summary>Why do exponential weights favor low-cost rollouts?</summary>

Give each sampled sequence prior mass $p_i>0$ with $\sum p_i=1$. Choose new masses $w_i$ to minimize expected cost plus a penalty for moving away from this prior:
$$\min_{w}\ \sum_i w_i S_i+\lambda\sum_i w_i\log(w_i/p_i),\qquad \sum_i w_i=1.$$
Differentiating in $w_i$ and adding a multiplier for normalization gives $S_i+\lambda(1+\log(w_i/p_i))+\nu=0$. Normalizing yields $w_i=p_i e^{-S_i/\lambda}/\sum_j p_j e^{-S_j/\lambda}$. Uniform prior masses recover the classroom update. This finite-batch result explains the weights. The stochastic dynamics and change-of-measure assumptions in path-integral MPC enter separately. [@mppi-paper]

</details>

<!-- present -->

## Worked two-candidate update

A sample influences the command through both its cost and its perturbation. To see their separate roles, suppose $S_1=2$, $S_2=4$, $\lambda=1$, and the first-input perturbations are $+1$ and $-1$. The weights are approximately 0.881 and 0.119. The first nominal input changes by about $+0.762$. With $\lambda$ near zero, the update approaches the best sample; with very large $\lambda$, it approaches zero in this symmetric example.

<!-- end present -->

Effective sample size, $1/\sum_iw_i^2$, helps diagnose whether only one rollout dominates. It is an optimization diagnostic, not a confidence interval.

<!-- present -->

### How much influence does the second rollout have?

<figure class="lecture-figure"><img src="images/temperature.png" alt="Weights of two candidates and their weighted first-input correction as temperature increases."><figcaption>The dotted line is the worked example at temperature 1. The first input changes continuously from the best candidate's correction toward the average correction.</figcaption></figure>

<!-- end present -->

### Inspect one controller update before running a whole episode

Suppose the first nominal acceleration is 3.8 m/s² with an upper limit of 4. Sample two perturbations, $+1$ and $-1$ m/s². The simulator actually evaluates 4 and 2.8. If the candidates receive equal weight, the updated acceleration should be 3.4. Averaging the originally drawn perturbations would keep 3.8 even though that is a different average from the actions just scored. In the P05 implementation, take the weighted mean of the **evaluated candidate sequences**. Keeping the candidates, their costs and the first input together makes this calculation easy to inspect.

A second diagnostic is to imagine multiplying every task cost by ten. At fixed temperature, the cost differences now count ten times as much in the exponent and the best samples dominate. Multiplying temperature by ten as well restores the original weights. Temperature therefore has to be interpreted on the scale of the cost. For the two-candidate example at temperature 1, the effective sample size is about 1.27 out of 2.

<!-- present -->

## Constraint handling and computation

A low rollout cost gives a sample more weight. Whether that sample obeys a physical limit depends on how we generated and scored it. Clipping controls enforces input bounds. A large cost for penetrating an obstacle only discourages penetration; it does not establish hard feasibility. Sampling may miss narrow feasible regions, especially with long horizons and independent noise at every time step. Correlated noise, a good nominal trajectory, or a reduced control basis can improve search.

<!-- end present -->

Batching compatible rollouts with MuJoCo 4's native `mujoco.batch.Batch` runs independent CPU simulations on a thread pool. Keep the same sample count and seeds when comparing execution strategies. Batch throughput and single-rollout latency answer different questions.

<!-- present -->

## From weighted shooting to MPPI

Start from a nominal input sequence, add noise and integrate each candidate in the predictive model. The path-integral derivation relates drift, control cost, diffusion and the change of sampling distribution. Its rollout score includes a likelihood correction when sampling under a changed control distribution. The P05 reference uses exponentiated task costs on clipped candidates as a weighted-shooting baseline. In practice, inspect the effective sample count $1/\sum_i w_i^2$ before trusting an update dominated by one candidate [@mppi-paper].

<!-- end present -->
<details class="derivation">
<summary>Where does the sampling correction come from?</summary>

Suppose the reference distribution for an input sample $v$ is $p=\mathcal N(0,\Sigma)$ and the proposal is $q=\mathcal N(u,\Sigma)$ with the same invertible covariance. To estimate a reference-weighted expectation using proposal samples, multiply each integrand by $p(v)/q(v)$. Writing $v=u+\epsilon$ and expanding both Gaussian exponents gives
$$\log\frac{p(v)}{q(v)}=-u^\top\Sigma^{-1}\epsilon-\tfrac12u^\top\Sigma^{-1}u.$$
Over independent samples in time the log ratios add. For a fixed nominal sequence, the last term is common to every candidate and cancels in normalized weights. The cross term varies across rollouts. In the exponential cost convention it contributes a score correction proportional to $\lambda u^\top\Sigma^{-1}\epsilon$. This calculation assumes unbounded Gaussian sampling. Clipping changes that distribution. Williams et al. derive the change of measure for stochastic controlled trajectories. [@mppi-paper]

</details>

<!-- present -->

## What the baseline does and does not claim

Our runnable exercise is an MPPI-inspired weighted stochastic-shooting baseline. Formal MPPI derivations impose a relationship between stochastic dynamics, control cost, and sampling distributions, and can require importance-sampling correction terms. We do not present the simplified update as that complete derivation.

<!-- end present -->

When bounds clip a candidate, compute the update from the *actual candidate minus nominal sequence*. Otherwise the weighted perturbation can point toward an input that was never evaluated. Shift the sequence after applying its first command and warm-start with a reasonable terminal command.

<!-- present -->

### Spend a fixed simulation budget

A 20-step horizon and 256 candidates require 5,120 model steps for one update. Doubling the horizon at fixed budget leaves 128 candidates. A longer look ahead can expose a future height violation, while fewer candidates give a sparser search over the inputs.

<!-- end present -->

In the [predictive control notebook](../../practices/p05-predictive-control/predictive.ipynb), use the same starting height and log the first acceleration, minimum predicted height and effective sample size. Repeat with several random seeds. Large differences in the first command tell you that the sampled batch matters at this budget. The importance-sampling treatment in Williams, Aldrich and Theodorou explains the additional terms needed to connect this classroom experiment to path-integral control. [@mppi-paper]

<!-- present -->

### Which flight trajectories determine the next input?

<figure class="lecture-figure"><img src="images/sampled-flight.png" alt="A batch of vertical flight predictions with its lowest-cost and weighted trajectories, beside cumulative weight by candidate rank."><figcaption>First P05 update from 1.6 m toward a 0.5 m target. The left panel shows every fourth candidate, and the right ranks all 256. The dotted line is target height.</figcaption></figure>

<!-- end present -->
<!-- discuss -->

**Discuss.** Can we average successful trajectories to get a successful robot motion? This linear altitude example permits averaging the states. For the nonlinear case, have students name a constraint the averaged motion could violate and propose a rollout check.

<!-- end discuss -->

In the altitude model the dynamics are linear. Starting each rollout at the same state makes the trajectory under the weighted mean input equal to the weighted mean of candidate trajectories. This is why the blue curve can be drawn directly from this batch. On a nonlinear robot, evaluate the new nominal sequence in its own rollout. An average of two feasible paths can pass through an obstacle or miss a contact. Use the cumulative-weight plot to tell whether the visually dense gray cloud actually contributed to the next command.

<!-- present -->

## Practice and exercise

Practice 5 compares constrained MPC, clipped LQR, and weighted shooting on the same vertical-flight task. Record seed sensitivity as well as tracking and violations. Increase sample count while holding the control period fixed and measure deadline overruns.

<!-- end present -->

**Check:** If every candidate has nearly identical cost, what is the update? Approximately the average perturbation, often near zero for symmetric noise. This can mean a flat local objective, too little exploration, or a cost bug. Inspect trajectories before merely lowering the temperature.
