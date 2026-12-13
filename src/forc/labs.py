"""LQR helpers and the DAgger reference experiment used by the figure and preset exporters."""
import numpy as np

def dlqr(A, B, Q, R):
    from scipy.linalg import solve_discrete_are

    P=solve_discrete_are(A,B,Q,R)
    return np.linalg.solve(R+B.T@P@B, B.T@P@A), P

def linearize_equilibrium(m, d):
    import mujoco

    n=2*m.nv+m.na
    A=np.zeros((n,n)); B=np.zeros((n,m.nu))
    mujoco.mj_forward(m,d)
    mujoco.mjd_transitionFD(m,d,1e-6,1,A,B,None,None)
    # Refresh forces and accelerations at trim after the derivative probes.
    mujoco.mj_forward(m, d)
    return A,B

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
