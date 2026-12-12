## Aim

Walk one PPO iteration on a CPU batch of Go2 robots, then compare that short run with the saved walking policy.

**Time:** about 120 minutes. The robots are Unitree Go2. The training loop is the course port of Kevin Zakka's [Go1 joystick example](https://github.com/kevinzakka/mjbatch/blob/main/examples/go1_joystick.py), which runs many MuJoCo simulations in one process through [mjbatch](https://github.com/kevinzakka/mjbatch). A few updates are the class. The 600-iteration reproduction is `practices/legged/README.md`, also on the [reproduction page](https://simeon-ned.github.io/forc/legged-setup/).

## Run from this repository

mjbatch 0.1.4 requires MuJoCo 3.14. The rest of the course stays on MuJoCo 3.13, so this practice uses its own environment. From the repository root:

~~~bash
uv venv /tmp/forc-p07 --python 3.12
uv pip install --python /tmp/forc-p07/bin/python mjbatch==0.1.4 mujoco-menagerie==2026.9.0
uv pip install --python /tmp/forc-p07/bin/python torch==2.9.0 --index-url https://download.pytorch.org/whl/cpu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
/tmp/forc-p07/bin/python practices/p07-reinforcement-learning/run.py
~~~

`run.py` stops until `bootstrap_mask` in `ppo.py` treats a time limit as continuing and a fall as terminal. After that, the same command prints the seven steps. The script prints them. It does not write a metrics file.

On a desktop, the saved policy can also be driven from the legged script: `/tmp/forc-p07/bin/python practices/legged/go2_joystick.py --play`.

## Tasks

1. Read the observation printed in step 1. Name one quantity the reward uses that the actor never sees.
2. Fill `bootstrap_mask`. Rerun and confirm step 3. In step 2, say which reward term should be worst when the command is forward and the action is zero.
3. Compare the untrained fall fraction in step 4 with the saved policy in step 7, on the same command.
4. Change `num_envs` or `horizon` in a copy of the configuration. Predict whether the step-6 track number has to rise, then record what it did.

## Expected checks

Eight robots and two updates do not learn to walk. The saved checkpoint is a different experiment: 256 environments and 600 iterations. Foot friction is redrawn at reset and is absent from the 50-entry observation.

## Submission

Submit the mask, the configuration you ran, the step 2 and step 7 numbers, and a paragraph on one failure. Include the exact command. Paste the [controller card](../../site/content/controller-card.md) into the report. The weekly practice rubric awards 40% for correctness and checks, 30% for the controlled comparison, 20% for interpretation, and 10% for reproducibility. A missing card costs the reproducibility points.

## Reading

[Go1 joystick, mjbatch](https://github.com/kevinzakka/mjbatch/blob/main/examples/go1_joystick.py) · [@ppo-paper] · [@go2-ppo]

## One batch, then the saved gait

[Open the practice notebook](learning.ipynb).

[Open the go2 browser experiment](https://simeon-ned.github.io/forc/experiments/control/?task=go2).
