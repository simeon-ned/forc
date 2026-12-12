# P07 · PPO locomotion with MuJoCo 4 native batching

`learning.ipynb` builds a Unitree Go2 control tick step by step: model and servos, `mujoco.batch.Batch`, resets and domain randomization, the 50-entry observation, reward terms, Gaussian actor/critic, on-policy rollout, timeout bootstrapping, GAE, and the clipped PPO update. It then evaluates the saved walking actor.

The construction follows Kevin Zakka's Apache-2.0 [mjbatch Go1 example](https://github.com/kevinzakka/mjbatch/blob/main/examples/go1_joystick.py), adapted to Go2 and MuJoCo 4's native API. There is no `mjbatch` dependency, isolated MuJoCo 3.14 environment, or hidden course locomotion module.

Allow about two hours. The short classroom run checks the implementation; it does not train a gait.

## Run

```bash
uv sync --locked --extra p07
uv run --locked --extra p07 jupyter lab practices/p07-reinforcement-learning/learning.ipynb
uv run --locked --extra p07 python scripts/run_practices.py --practice p07
```

With conda, use `python scripts/setup_conda.py p07` and open the notebook with `python -m jupyterlab`.

The longer 256-environment, 600-iteration reproduction is `practices/legged/go2_joystick.py`; it also uses native `Batch`. See `practices/legged/README.md`.

## Submit

Complete the notebook exercises. Report batch shapes, timeout/fall handling, reward and physical tracking separately, wall time, and one failed condition. For saved-policy evaluation, vary commands or friction with paired resets.

Include the controller card: observation, action units, policy/servo rates, forbidden simulator quantities, and an expected failure with its measurement. The weekly rubric awards 40% for correctness and checks, 30% for controlled comparison, 20% for interpretation, and 10% for reproducibility.
