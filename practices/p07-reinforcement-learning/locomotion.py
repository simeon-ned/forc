"""Step through PPO on a CPU batch of Go2 robots.

This is the class session. It follows Kevin Zakka's Go1 joystick example
(https://github.com/kevinzakka/mjbatch/blob/main/examples/go1_joystick.py)
through the course Go2 port in practices/legged/go2_joystick.py. A few dozen
updates on a handful of robots show the loop. They do not produce a gait.
The saved policy is the reference walker.
"""
import sys
from pathlib import Path

import numpy as np

from ppo import bootstrap_mask, bootstrap_ready, observation_names

PRACTICE = Path(__file__).resolve().parent
LEGGED = PRACTICE.parents[1] / "legged"


def _joystick():
    if str(LEGGED) not in sys.path:
        sys.path.insert(0, str(LEGGED))
    import go2_joystick as joy

    joy.DEVICE = "cpu"
    joy.ACTOR = "cpu"
    return joy


def rollout(joy, actor, env, horizon):
    """Collect one horizon. Bootstrap time limits inside the reward, then reset falls."""
    obs = env.obs()
    keys = ("obs", "act", "logp", "val", "rew", "alive")
    buf = {key: [] for key in keys}
    falls = episodes = 0
    means = []
    for _ in range(horizon):
        import torch

        with torch.no_grad():
            mean, value = actor(torch.as_tensor(obs))
        mean, value = mean.numpy(), value.numpy()
        log_std = actor.log_std.detach().cpu().numpy()
        noise = env.rng.standard_normal(mean.shape).astype(np.float32)
        action = mean + np.exp(log_std) * noise
        reward, done, fell, terms = env.step(action)
        nxt = env.obs()
        boot = np.asarray(bootstrap_mask(done, fell), bool)
        if np.any(boot):
            with torch.no_grad():
                continuation = actor(torch.as_tensor(nxt[boot]))[1].numpy()
            reward = np.array(reward, copy=True)
            reward[boot] += joy.GAMMA * continuation
        logp = joy.log_density(noise, log_std)
        for key, column in (
            ("obs", obs), ("act", action), ("logp", logp),
            ("val", value), ("rew", reward), ("alive", np.asarray(~done, np.float32)),
        ):
            buf[key].append(column)
        means.append([float(np.mean(terms[name])) for name in joy.REWARD])
        finished = np.flatnonzero(done)
        if finished.size:
            episodes += int(finished.size)
            falls += int(np.sum(fell[finished]))
            env.reset(finished)
            nxt = env.obs()
        obs = nxt
    import torch

    batch = {key: torch.as_tensor(np.stack(columns), dtype=torch.float32) for key, columns in buf.items()}
    with torch.no_grad():
        batch["last_val"] = actor(torch.as_tensor(obs))[1]
    stats = dict(zip(joy.REWARD, np.mean(means, axis=0), strict=True))
    stats["falls"] = falls / max(episodes, 1)
    return batch, stats


def hold_command(env, command):
    env.command[:] = command
    env.until[:] = 1.0e9


def evaluate(joy, actor, env, command, steps):
    """Actor mean, no exploration noise, one fixed joystick command."""
    import torch

    hold_command(env, command)
    speeds = []
    falls = 0
    for _ in range(steps):
        with torch.no_grad():
            action = actor(torch.as_tensor(env.obs()))[0].numpy()
        _, _, fell, _ = env.step(action)
        speeds.append(env.vel[:, 0].copy())
        if np.any(fell):
            falls += int(np.sum(fell))
            env.reset(np.flatnonzero(fell))
            hold_command(env, command)
    return {
        "mean_forward_speed": float(np.mean(speeds)),
        "command_forward_speed": float(command[0]),
        "falls": falls,
    }


def session(cfg):
    import torch

    torch.manual_seed(int(cfg["seed"]))
    torch.set_num_threads(1)
    joy = _joystick()
    joy.EPOCHS = int(cfg.get("epochs", 2))
    joy.MINIBATCHES = int(cfg.get("minibatches", 2))
    joy.HORIZON = int(cfg["horizon"])
    n = int(cfg["num_envs"])
    horizon = int(cfg["horizon"])
    command = np.asarray(cfg["eval_command"], np.float64)

    print("Step 1. One batched observation")
    env = joy.Go2(n, seed=int(cfg["seed"]))
    obs = env.obs()
    print(f"  {n} robots, observation {tuple(obs.shape)}")
    for name, start, stop in observation_names():
        print(f"  [{start:2d}:{stop:2d}]  {name}")
    print("  Foot forces and the friction draw change the reward. They are not in this vector.")

    print("Step 2. One control tick at zero action, command held")
    hold_command(env, command)
    _, _, fell, terms = env.step(np.zeros((n, joy.ACT_DIM), np.float32))
    for name in joy.REWARD:
        print(f"  {name:8s}  {float(np.mean(terms[name])):+.3f}  weight {joy.REWARD[name]:+.2f}")
    print(f"  falls on this tick: {int(np.sum(fell))}")

    print("Step 3. Time limit versus fall")
    print("  bootstrap_mask is on. A fall does not bootstrap. A time limit does.")

    print(f"Step 4. Untrained rollout, horizon {horizon}")
    actor = joy.ActorCritic().to("cpu")
    batch, stats = rollout(joy, actor, env, horizon)
    print(f"  track {stats['track']:.3f}  turn {stats['turn']:.3f}  fall fraction {stats['falls']:.2f}")

    print("Step 5. One clipped PPO update on that batch")
    advantage, returns = joy.gae(batch)
    print(f"  advantage mean {float(advantage.mean()):+.4f}  return mean {float(returns.mean()):+.3f}")
    opt = torch.optim.Adam(actor.parameters(), lr=joy.LR)
    joy.update(actor, opt, batch, advantage, returns)

    print(f"Step 6. {int(cfg['iters'])} more collect-and-update cycles on CPU")
    for i in range(int(cfg["iters"])):
        batch, stats = rollout(joy, actor, env, horizon)
        joy.update(actor, opt, batch, *joy.gae(batch))
        print(f"  cycle {i + 1}: track {stats['track']:.3f}  falls {stats['falls']:.2f}")
    print("  This many updates do not learn a gait. The next step loads the saved policy.")

    print("Step 7. Saved policy on the same command")
    policy = LEGGED / "assets" / "go2_policy.pt"
    if not policy.is_file():
        print(f"  No checkpoint at {policy}. The short run above is the whole session.")
        return {"short_run_track": stats["track"], "saved_policy": None}
    actor.load_state_dict(torch.load(policy, map_location="cpu"))
    result = evaluate(joy, actor, env, command, int(cfg["eval_steps"]))
    print(
        f"  command {result['command_forward_speed']:.2f} m/s, "
        f"mean forward speed {result['mean_forward_speed']:.2f} m/s, "
        f"falls {result['falls']}"
    )
    result["short_run_track"] = float(stats["track"])
    return result
