"""Headless reference experiments for FORC. Each function returns metrics and a trace."""
import time
import numpy as np
from .numerics import dense_mass, tangent_error

def dlqr(A, B, Q, R):
    from scipy.linalg import solve_discrete_are

    P=solve_discrete_are(A,B,Q,R)
    return np.linalg.solve(R+B.T@P@B, B.T@P@A), P

def simulation(cfg):
    """Inspect Menagerie robot dimensions and the generalized force balance."""
    import mujoco
    from .scenes import load_robot

    m = load_robot("universal_robots_ur5e")
    m.opt.timestep = cfg["dt"]
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ACTUATION
    d = mujoco.MjData(m)
    d.qpos[:] = [-0.6, -1.2, -2.1, 0.7, 0.7, 0.7]
    d.qvel[:] = np.linspace(-0.1, 0.1, m.nv)
    mujoco.mj_forward(m, d)
    M = dense_mass(m, d)
    residual = (M @ d.qacc + d.qfrc_bias - d.qfrc_passive
                - d.qfrc_actuator - d.qfrc_applied - d.qfrc_constraint)
    rows = []
    for _ in range(cfg["steps"]):
        mujoco.mj_step(m, d)
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise ValueError("Non-finite state in passive UR5e simulation")
        rows.append([d.time, *d.qpos, *d.qvel])
    dimensions = {"universal_robots_ur5e": {"nq": m.nq, "nv": m.nv, "nu": m.nu}}
    for name in ("unitree_g1", "unitree_go2"):
        robot = load_robot(name)
        dimensions[name] = {"nq": robot.nq, "nv": robot.nv, "nu": robot.nu}
    metrics = {"force_residual": float(np.linalg.norm(residual)),
               "minimum_mass_eigenvalue": float(np.linalg.eigvalsh(M).min()),
               "robots": dimensions, "actuation_enabled": False}
    columns = ["time", *[f"q{i + 1}" for i in range(m.nq)],
               *[f"v{i + 1}" for i in range(m.nv)]]
    return metrics, (columns, rows)

def manipulator(cfg):
    from .manipulator import manipulator as experiment
    return experiment(cfg)

def linearize_equilibrium(m, d):
    import mujoco

    n=2*m.nv+m.na
    A=np.zeros((n,n)); B=np.zeros((n,m.nu))
    mujoco.mj_forward(m,d)
    mujoco.mjd_transitionFD(m,d,1e-6,1,A,B,None,None)
    # Refresh forces and accelerations at trim after the derivative probes.
    mujoco.mj_forward(m, d)
    return A,B

def _regulation_trial(model, ref, A, B, Q, effort, release, steps, save_states=False):
    import mujoco

    gain, _ = dlqr(A, B, Q, effort * np.eye(model.nu))
    state = mujoco.MjData(model)
    state.qpos[:] = ref.qpos
    mujoco.mj_integratePos(model, state.qpos, np.asarray(release), 1.0)
    errors, outside, states = [], [], []
    peak = 0.0
    clipped = 0
    for k in range(steps):
        error = tangent_error(model, ref.qpos, state.qpos, ref.qvel, state.qvel)
        requested = ref.ctrl - gain @ error
        state.ctrl[:] = np.clip(requested, *model.actuator_ctrlrange.T)
        if k == 0:
            initial = float(np.linalg.norm(error))
            first_requested, first_applied = requested.tolist(), state.ctrl.tolist()
        clipped += int(np.any(np.abs(requested - state.ctrl) > 1e-10))
        peak = max(peak, float(np.max(np.abs(state.ctrl))))
        outside.append(np.max(np.abs(error[:model.nv])) > 0.01)
        mujoco.mj_step(model, state)
        errors.append(np.linalg.norm(tangent_error(model, ref.qpos, state.qpos, ref.qvel, state.qvel)))
        if save_states:
            states.append([state.time, *state.qpos, *state.qvel])

    metrics = dict(nq=model.nq, nv=model.nv, equilibrium_acceleration=float(np.linalg.norm(ref.qacc)),
                   closed_loop_spectral_radius=float(np.max(np.abs(np.linalg.eigvals(A - B @ gain)))),
                   initial_error=initial, final_error=float(errors[-1]),
                   rms_tangent_error=float(np.sqrt(np.mean(np.square(errors)))),
                   saturation_fraction=clipped / steps, clipped_samples=clipped,
                   first_requested_N=first_requested, first_applied_N=first_applied, peak_applied_N=peak)
    if model.nv == 6:
        last_outside = np.flatnonzero(outside)
        settled = int(last_outside[-1]) + 1 if last_outside.size else 0
        metrics["pose_settling_s"] = settled * model.opt.timestep if settled < steps else None
    return metrics, states


def lqr(cfg):
    """Run the configured local stabilization trials and save the baseline hover trajectory."""
    import mujoco
    from .models import cartpole, quadrotor

    cart = cartpole(cfg["dt"])
    upright = mujoco.MjData(cart)
    A, B = linearize_equilibrium(cart, upright)
    metrics = {}
    metrics["cartpole"], _ = _regulation_trial(cart, upright, A, B, np.diag([15, 50, 2, 3]),
                                               0.1, [0.15, 0.12], cfg["steps"])

    x2 = quadrotor(cfg["dt"])
    hover = mujoco.MjData(x2)
    hover.ctrl[:] = x2.key("hover").ctrl
    A, B = linearize_equilibrium(x2, hover)
    Q = np.diag([20, 20, 40, 10, 10, 5, 2, 2, 4, 1, 1, 1])
    release = cfg.get("hover_release", [0.12, -0.10, 0.12, 0.06, -0.04, 0.05])
    metrics["quadrotor"], states = _regulation_trial(x2, hover, A, B, Q, 0.1, release, cfg["steps"], True)
    if "comparison_rotor_effort" in cfg:
        metrics["quadrotor_high_effort_penalty"], _ = _regulation_trial(
            x2, hover, A, B, Q, cfg["comparison_rotor_effort"], release, cfg["steps"])

    if "stance_push_N" in cfg:
        from .go2_stance import push_trial, stance_reference, stance_weights

        model, ref = stance_reference()
        A, B = linearize_equilibrium(model, ref)
        gain, _ = dlqr(A, B, *stance_weights(model))

        def control(state):
            error = tangent_error(model, ref.qpos, state.qpos, ref.qvel, state.qvel)
            state.ctrl[:] = np.clip(ref.ctrl - gain @ error, *model.actuator_ctrlrange.T)

        fore_aft = cfg["stance_push_N"]
        lateral = cfg.get("stance_lateral_push_N", fore_aft)
        pushes = ((fore_aft, 0), (-fore_aft, 0), (0, lateral), (0, -lateral))
        metrics["go2_stance"] = {
            "closed_loop_spectral_radius": float(np.max(np.abs(np.linalg.eigvals(A - B @ gain)))),
            "trials": [push_trial(model, ref, control, fx, fy)[0] for fx, fy in pushes],
        }
    columns = ["time", "x", "y", "z", "qw", "qx", "qy", "qz", "vx", "vy", "vz", "wx", "wy", "wz"]
    return metrics, (columns, states)


def predictive(cfg):
    """Compare MPC, clipped LQR, and MPPI-inspired weighted shooting in vertical flight."""
    from scipy.optimize import minimize

    dt=cfg["dt"]; A=np.array([[1,dt],[0,1.]])
    B=np.array([[dt*dt/2],[dt]])
    Q=np.diag([12.,2.]); R=np.array([[0.2]])
    K,P=dlqr(A,B,Q,R); N=cfg["horizon"]; lo,hi=cfg["acceleration_bounds"]
    target=cfg["target_height"]; metrics={}; trace=[]
    def rollout(x,U):
        states=[]
        for u in U:
            x=A@x+B[:,0]*u; states.append(x.copy())
        return np.array(states)
    def objective(U,x):
        X=rollout(x,U)
        return float(np.einsum("ni,ij,nj->",X,Q,X)+0.2*(U@U)+X[-1]@P@X[-1])
    for method in ("clipped_lqr","mpc","weighted_shooting"):
        rng=np.random.default_rng(cfg["seed"]); x=np.array([cfg["initial_height"]-target,0.])
        U=np.zeros(N); errors=[]; violations=0; failures=0; times=[]; effective=[]
        for k in range(cfg["steps"]):
            tic=time.perf_counter()
            if method=="clipped_lqr": u=float(np.clip((-K@x).item(),lo,hi))
            elif method=="mpc":
                def limits(U):
                    z=rollout(x,U)[:,0]+target
                    return np.r_[z-cfg["height_bounds"][0],cfg["height_bounds"][1]-z]
                opt=minimize(objective,U,args=(x,),method="SLSQP",bounds=[(lo,hi)]*N,
                    constraints={"type":"ineq","fun":limits},options={"maxiter":60,"ftol":1e-6})
                if opt.success and np.min(limits(opt.x))>=-1e-5:
                    U=opt.x; u=float(U[0])
                else:
                    failures+=1; u=float(np.clip((-K@x).item(),lo,hi))
            else:
                candidates=np.clip(U+rng.normal(0,cfg["noise"],(cfg["samples"],N)),lo,hi)
                X=np.repeat(x[None,:],cfg["samples"],axis=0); scores=np.zeros(cfg["samples"])
                for j in range(N):
                    X=X@A.T+candidates[:,j,None]*B[:,0]
                    scores+=np.einsum("ni,ij,nj->n",X,Q,X)+0.2*candidates[:,j]**2
                    violation=np.maximum(cfg["height_bounds"][0]-(X[:,0]+target),0)+np.maximum(X[:,0]+target-cfg["height_bounds"][1],0)
                    scores+=1e4*violation**2
                scores+=np.einsum("ni,ij,nj->n",X,P,X)
                weights=np.exp(-(scores-scores.min())/cfg["temperature"]); weights/=weights.sum()
                # Use evaluated clipped candidates, not unbounded noise.
                U=weights@candidates; u=float(U[0]); effective.append(float(1/(weights@weights)))
            times.append(time.perf_counter()-tic)
            x=A@x+B[:,0]*u; z=x[0]+target
            errors.append(float(x[0])); violations+=int(z<cfg["height_bounds"][0]-1e-6 or z>cfg["height_bounds"][1]+1e-6)
            if method=="mpc": trace.append([(k+1)*dt,z,x[1],u])
            U=np.r_[U[1:],0.]
        metrics[method]={"rms_height_error":float(np.sqrt(np.mean(np.square(errors)))),
            "final_height_error":float(abs(x[0])),"height_violations":violations,"solver_failures":failures,
            "max_compute_seconds":max(times),"mean_compute_seconds":float(np.mean(times)),
            "mean_effective_samples":float(np.mean(effective)) if effective else None}
    return metrics,(["time","height","vertical_velocity","acceleration_from_hover"],trace)

def imitation(cfg):
    """Compare BC and DAgger with a small restricted polynomial student."""
    rng=np.random.default_rng(cfg["seed"]); dt=cfg["dt"]
    def expert(x): return float(np.clip(-2*x[0]-1.5*x[1],-1.5,1.5))
    def features(x): return np.array([1,x[0],x[1],x[0]**3,x[1]**3])
    def policy(w,x): return float(np.clip(features(x)@w,-1.5,1.5))
    def dynamics(x,u): return np.array([x[0]+dt*x[1]+0.5*dt*dt*u,x[1]+dt*u])
    def episode(x,w=None):
        states=[]; labels=[]; cost=0.
        for _ in range(cfg["steps"]):
            states.append(x.copy()); labels.append(expert(x))
            u=expert(x) if w is None else policy(w,x)
            cost+=float(x@x+0.1*u*u); x=dynamics(x,u)
        return np.array(states),np.array(labels),cost/cfg["steps"]
    def fit(X,y):
        F=np.array([features(x) for x in X])
        return np.linalg.solve(F.T@F+cfg["ridge"]*np.eye(F.shape[1]),F.T@y)
    # Split episodes, never adjacent rows of the same episode.
    train=[episode(rng.uniform(-0.3,0.3,2)) for _ in range(cfg["episodes"])]
    X=np.concatenate([a[0] for a in train]); y=np.concatenate([a[1] for a in train])
    validation=[episode(rng.uniform(-0.3,0.3,2)) for _ in range(8)]
    heldX=np.concatenate([a[0] for a in validation]); heldY=np.concatenate([a[1] for a in validation])
    eval_rng=np.random.default_rng(cfg["seed"]+10000)
    starts=eval_rng.uniform(-1.5,1.5,(32,2))
    results=[]; labels=len(y)
    w=fit(X,y)
    for i in range(cfg["rounds"]+1):
        results.append({"round":i,"expert_labels":labels,
            "expert_validation_mse":float(np.mean([(policy(w,x)-a)**2 for x,a in zip(heldX,heldY)])),
            "rollout_cost":float(np.mean([episode(x.copy(),w)[2] for x in starts]))})
        if i==cfg["rounds"]: break
        new=[episode(rng.uniform(-1.5,1.5,2),w) for _ in range(cfg["episodes"])]
        X=np.r_[X,np.concatenate([a[0] for a in new])]; y=np.r_[y,np.concatenate([a[1] for a in new])]
        labels=len(y); w=fit(X,y)
    return {"expert_rollout_cost":float(np.mean([episode(x.copy())[2] for x in starts])),
            "iterations":results,"scope":"Restricted polynomial student, simulation expert, fixed evaluation episodes."},(
            ["round","expert_labels","expert_validation_mse","rollout_cost"],
            [[r[k] for k in ("round","expert_labels","expert_validation_mse","rollout_cost")] for r in results])

def reinforcement(cfg):
    """Tabular Q-learning on a finite-state position-regulation MDP."""
    rng=np.random.default_rng(cfg["seed"]); n=41; center=20
    actions=np.array([-1,0,1]); Q=np.zeros((n,3))
    def transition(s,a):
        ns=int(np.clip(s+actions[a],0,n-1))
        reward=-((ns-center)/20)**2-0.01*float(actions[a]**2)
        return ns,reward,ns==center
    history=[]
    for episode in range(cfg["episodes"]):
        s=int(rng.integers(n))
        if s==center: continue
        total=0.
        for step in range(cfg["steps"]):
            a=int(rng.integers(3)) if rng.random()<cfg["epsilon"] else int(np.argmax(Q[s]))
            ns,r,terminal=transition(s,a)
            target=r+(0 if terminal else cfg["gamma"]*Q[ns].max())
            Q[s,a]+=cfg["alpha"]*(target-Q[s,a])
            s=ns; total+=r
            if terminal: break
            # A training cutoff does not turn the underlying state into a terminal state.
        history.append([episode,total,step+1])
    def evaluate(kind):
        successes=0; costs=[]
        erng=np.random.default_rng(cfg["seed"]+999)
        for start in [s for s in range(n) if s!=center]:
            s=start; total=0.
            for _ in range(cfg["steps"]):
                if kind=="learned": a=int(np.argmax(Q[s]))
                elif kind=="baseline": a=0 if s>center else 2
                else: a=int(erng.integers(3))
                s,r,done=transition(s,a); total-=r
                if done: successes+=1; break
            costs.append(total)
        return {"success_rate":successes/(n-1),"mean_cost":float(np.mean(costs))}
    return {k:evaluate(k) for k in ("learned","baseline","random")},(["episode","return","steps"],history)
