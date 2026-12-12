## From feedback to tool-pose control

In this two-hour practice you will send joint torques to a six-joint UR5e, first to move its joints and then to place its tool. You will give a seven-joint Franka Panda the same six-coordinate task and use its remaining freedom to change the elbow posture. Start with the feedback loop from P02 and the force balance from lecture 4.

![Two simulated Franka postures holding the same tool pose, alongside the measured tool displacement.](images/panda-posture.png)

The blue ring marks the elbow and the orange ring marks the tool. In the right panel, both controllers ask for the same posture change. Predict why their tool errors differ.

Play the recorded runs below each controller, or <a href="torque_control.ipynb" download>download the worked notebook</a> to change the gains and run it in Jupyter. The plots and recordings use the same trajectory. In section 4, start the UR5e off its reference and compare evaluating inverse dynamics at the measured joints with evaluating feedforward along the planned motion. Watch for static sag under joint PD, tracking lag during the faster reach, and tool drift when an elbow command is added. The course page also includes live UR5e and Panda demos.

## Run the practice

From the repository root, start Jupyter with the P03 environment. The notebook uses the course Python helpers and Menagerie assets. It runs in a fresh kernel.

~~~bash
uv run --locked --extra p03 jupyter lab practices/p03-manipulator/torque_control.ipynb
~~~

With conda, run `python scripts/setup_conda.py p03` and open the same notebook using `python -m jupyterlab`. The [shared setup guide](../README.md) covers installation and rendering.

After the notebook, use the [end-effector control and rotation-error notes](pose-error-nullspace.pdf) with the [Panda moving-cube exercise](panda_cube.py). Launch the script from the repository root. Press **C** to change the controller and **T** to change the target.

~~~bash
uv run --locked --extra p03 python practices/p03-manipulator/panda_cube.py
~~~

For a headless reference run, use the command below. It writes the configuration and controller metrics to `metrics.json` and the computed-torque joint history to `trajectory.csv`. Change one parameter at a time and use a new output directory for each run.

~~~bash
uv run --locked --extra p03 python practices/p03-manipulator/run.py --output outputs/p03-manipulator/baseline
~~~

**Reading.** Review the manipulator force balance, inverse dynamics and Jacobian transpose in the motion-control chapters. [@siciliano] [@lynch-park] [@mujoco-api]

## Submission

Paste the [controller card](../../site/content/controller-card.md) into the report with the run command, configuration, and a labeled comparison. The weekly practice rubric awards 40% for correctness and checks, 30% for the controlled comparison, 20% for interpretation, and 10% for reproducibility. A missing card costs the reproducibility points.
