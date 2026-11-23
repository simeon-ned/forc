# Go2 locomotion and G1 motion tracking

The standard P05, P07 and P08 notebooks read the saved experiments and run single-robot Go2 inference in the course environment. The optional commands below reproduce training and trajectory optimization. Run them from the repository root.

## Sources and assets

The tracker, retargeted clip, G1 XML, theme and viewer are from Kevin Zakka's [mjbatch examples at 4cba779](https://github.com/kevinzakka/mjbatch/tree/4cba7799b0e5265cdb96f6d520a491ace4dad9ae/examples), Apache-2.0. The joystick code adapts his Go1 PPO task to Menagerie's Go2. The course generated the checkpoint from seed 0 in 256 parallel environments for 600 iterations. The Go2 model uses FL, FR, RL, RR actuator order, home joint angles, 22 mm collision spheres with co-located touch sites, the model's joint damping and armature, and position servos with explicit output torque bounds. The physics step is 4 ms; the actor runs every 20 ms. The native Python evaluation loads the Menagerie meshes. Browser physics uses a compact MJCF, and the viewer animates the Menagerie visual meshes from the resulting body poses. The sensor and actuator interfaces are shared with the training model.

G1 uses the upstream reduced flip model and the supplied retargeted reference at 50 Hz. The saved plan contains predicted states, feedforward torques and local feedback gains. The browser trace is a fresh closed-loop replay in MuJoCo. The G1 stepping comparison uses the 29-actuator Menagerie G1. The twelve policy outputs address the legs by joint name. The seventeen upper-body servos hold their home targets. See LICENSE, LICENSE-G1, LICENSE-Go2 and LICENSE-Unitree-RL.

## Optional reproduction environment

The course core pins MuJoCo 3.13. These upstream batch examples use mjbatch 0.1.4 and its exact MuJoCo 3.14 dependency. Use an isolated environment. The following Linux commands select the CPU PyTorch build.

~~~bash
uv venv /tmp/forc-robots --python 3.12
uv pip install --python /tmp/forc-robots/bin/python mjbatch==0.1.4 mujoco-menagerie==2026.9.0 scipy==1.18.1
uv pip install --python /tmp/forc-robots/bin/python torch==2.9.0 --index-url https://download.pytorch.org/whl/cpu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
/tmp/forc-robots/bin/python practices/legged/window_exercise.py --start 85 --length 10
/tmp/forc-robots/bin/python practices/legged/g1_flip.py --headless
/tmp/forc-robots/bin/python practices/legged/go2_joystick.py
/tmp/forc-robots/bin/python practices/legged/export_examples.py
~~~

A full solve or training run updates the corresponding local saved plan or checkpoint. On a desktop, add `--play` to either upstream-style entry point to replay the flip or drive Go2. The core notebook's scripted commands also work headlessly. The browser stores the exported policy, robot XML and traces under site/public/experiments/control/data.

## G1 stepping and fixed-support balance

Use the official model and checkpoint at the same revision. With the repository root as the working directory:

~~~bash
git clone https://github.com/unitreerobotics/unitree_rl_gym.git /tmp/forc-unitree
git -C /tmp/forc-unitree checkout 276801e46c5d433564f24658bac64f254b7d2d4b
PYTHONPATH=src /tmp/forc-robots/bin/python practices/legged/g1_balance.py /tmp/forc-unitree --push 60 --output /tmp/g1-push.json
PYTHONPATH=src /tmp/forc-robots/bin/python practices/legged/export_disturbances.py /tmp/forc-unitree
~~~

Compare the pelvis push from 2.0 to 2.1 seconds. The fixed-support baseline predicts the COM in two horizontal axes and distributes the requested ankle moments across the stance feet. The actor can take steps. Report the first fall and each run's duration as well as COM displacement. The exported course trace uses the same robot, input disturbance and initial conditions for both strategies.

On the course development machine, CPU training took roughly 100 s for 600 iterations; the G1 solve took roughly 21 s. Hardware, BLAS threading and batch-runtime versions affect those times. The ordinary class exercises use the supplied checkpoints and traces.
