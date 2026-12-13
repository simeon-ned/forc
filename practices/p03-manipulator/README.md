# P03 · Manipulator torque and task-space control

`torque_control.ipynb` derives and implements joint PD, gravity compensation, computed torque, tool-pose feedback, and nullspace posture control. It runs paired UR5e and Franka Panda experiments with all model and controller code visible in the notebook.

Allow about two hours. Review the mechanical force balance and Lecture 4 before starting.

## Run

```bash
uv sync --extra lab   # once; plain `uv sync` is enough for VS Code
source .venv/bin/activate   # Windows: .venv\Scripts\activate
jupyter lab practices/p03-manipulator/torque_control.ipynb
python scripts/run_practices.py --practice p03
```

The optional `panda_cube.py` desktop exercise and `pose-error-nullspace.pdf` provide additional tool-pose practice.

## Submit

Include the controller card, exact command, model versions, labeled joint and tool-error comparisons, saturation measurements, and one failure interpretation. Try a torque-limit or payload change while holding all other conditions fixed.

The weekly rubric awards 40% for correctness and checks, 30% for controlled comparison, 20% for interpretation, and 10% for reproducibility.
