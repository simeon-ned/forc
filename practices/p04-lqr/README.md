The practice starts with a cart that must move away from its mark to catch a leaning pole. Once we understand that first force, we can follow the same feedback calculation on a hovering X2 and on Go2 holding a handstand on its two front feet. The notebook contains the two worked examples, including a replay of the cart trajectory. In the final exercise you design the Go2 controller in a Python script. Allow about two hours for the practice. [Open the Python notebook](hover.ipynb)

<details>
<summary>Running the practice locally</summary>

Launch JupyterLab from the repository root. The shared setup guide covers installation and rendering. [Practice setup](../README.md)

~~~bash
uv run --locked --extra p04 --extra notebooks jupyter lab practices/p04-lqr/hover.ipynb
~~~

Near the end of the hover section, run the viewer cell on a desktop kernel. Once the X2 settles, double-click its fuselage and Ctrl + right-drag to push it. Ctrl + left-drag applies a torque. The X2 viewer applies 10% of the native mouse force and torque. Press R to reset and close the window to return to Jupyter. Set `OPEN_VIEWER = False` to skip the window.

For Go2, start the native viewer from the repository root.

~~~bash
uv run --locked --extra p04 python practices/p04-lqr/run.py
~~~

On macOS use `mjpython` in place of `python` for the Go2 viewer. Double-click the trunk and use the same mouse controls as on the X2. Go2 applies 5% of the native mouse force and torque. The viewer runs until you close it. R resets the stance so you can repeat a push.

Start with `stance_reference` in the practice script. It loads Go2 with its trunk pitched 85° nose-down and both hind legs in the air. The script adjusts the trunk height and front-leg angles until the two front contacts balance gravity. MuJoCo inverse dynamics then gives the joint torques that hold the pose. The first TODO asks for the sampled state and input matrices around that equilibrium. The second asks for the discrete LQR gain. Run the starter once to record the zero-torque baseline. Gravity, contact and the scheduled pushes remain active. Use the MuJoCo and SciPy calls from the notebook to complete both TODOs, then repeat the trials with feedback. You can follow each applied force and foot-clearance measurement in `push_trial`. [Open the practice script](run.py)

~~~bash
uv run --locked --extra p04 python practices/p04-lqr/run.py --headless --output outputs/p04-lqr/baseline
# After completing both TODOs
uv run --locked --extra p04 python practices/p04-lqr/run.py --headless --output outputs/p04-lqr/lqr
~~~

With conda, install the profile using `python scripts/setup_conda.py p04` and run `python practices/p04-lqr/run.py`. In headless mode the completed script checks the gain dimensions and closed-loop poles, then applies a 0.1 s push in each of four separate eight-second runs. The trunk receives +6 N and −6 N along world x (fore–aft), then +20 N and −20 N along world y (sideways). Each output directory contains a `metrics.json` with the controller mode, recovery metrics and, for LQR, the pole magnitude. The time histories for all four pushes are in `trajectory.csv`, with columns for horizontal COM offset, both hind-foot clearances, trunk orientation error, and whether both front feet were the only floor contacts. Use `--config` and `--output` to keep separate trials.

</details>

<details>
<summary>Submission and reading</summary>

Include your completed Go2 script, configuration, run command, and a labeled plot or numerical comparison for each application. The final notebook section lists the measurements for your discussion. Paste the [controller card](../../site/content/controller-card.md) into the report. The rubric awards 40% for correctness and checks, 30% for the controlled comparison, 20% for interpretation, and 10% for reproducibility. A missing card costs the reproducibility points.

The lecture and simulator references are [@mit-lqr], [@mit-legged], and [@mujoco-api].

</details>
