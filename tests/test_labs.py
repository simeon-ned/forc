import ast
import json
from pathlib import Path

import mujoco
import numpy as np
import yaml
from mujoco.batch import Batch
from forc import labs

ROOT = Path(__file__).resolve().parents[1]
P06_CONFIG = dict(seed=7, dt=0.05, steps=30, episodes=3, rounds=2, ridge=0.01)


def test_lqr_scalar_solution():
    gain, value = labs.dlqr(np.ones((1, 1)), np.ones((1, 1)),
                            np.ones((1, 1)), np.ones((1, 1)))
    assert np.allclose(value, (1 + np.sqrt(5)) / 2)
    assert np.allclose(gain, 0.6180339887498949)


def test_dagger_aggregates_expert_labels():
    result, _ = labs.imitation(P06_CONFIG)
    assert [row["expert_labels"] for row in result["iterations"]] == [90, 180, 270]
    assert all(np.isfinite(row["rollout_cost"]) for row in result["iterations"])


def notebook_paths():
    metadata = sorted((ROOT / "practices").glob("p*/practice.yml"))
    metadata += sorted((ROOT / "practices/drafts").glob("*/practice.yml"))
    paths = []
    for item in metadata:
        spec = yaml.safe_load(item.read_text())
        for name in dict.fromkeys([spec["entrypoint"], *spec.get("notebooks", [])]):
            entry = item.parent / name
            assert entry.is_file(), entry
            assert entry.suffix == ".ipynb", entry
            paths.append(entry)
    return paths


def test_every_practice_notebook_is_listed():
    listed = set(notebook_paths())
    on_disk = set((ROOT / "practices").glob("p*/*.ipynb")) | set((ROOT / "practices/drafts").glob("*/*.ipynb"))
    assert on_disk == listed, sorted(map(str, on_disk ^ listed))


def test_tutorials_define_algorithms_without_hidden_course_imports():
    for path in notebook_paths():
        notebook = json.loads(path.read_text())
        code = "\n".join("".join(cell["source"]) for cell in notebook["cells"]
                         if cell["cell_type"] == "code")
        tree = ast.parse(code)
        imports = {alias.name.split(".")[0] for node in ast.walk(tree)
                   if isinstance(node, ast.Import) for alias in node.names}
        imports |= {node.module.split(".")[0] for node in ast.walk(tree)
                    if isinstance(node, ast.ImportFrom) and node.module}
        assert "forc" not in imports, path
        assert "mjbatch" not in imports, path
        assert all(not cell.get("outputs") for cell in notebook["cells"]), path


def test_drafts_use_native_batch_and_declare_upstream_sources():
    for name in ("mppi",):
        path = ROOT / f"practices/drafts/{name}/{name}.ipynb"
        source = path.read_text()
        assert "mujoco.batch" in source
        assert "github.com/kevinzakka/mjbatch" in source
        assert "Status" in source and "draft" in source.lower()


def test_g1_ilqr_is_the_core_predictive_practice():
    metadata = yaml.safe_load((ROOT / "practices/p05-predictive-control/practice.yml").read_text())
    assert metadata["entrypoint"] == "g1_flip.ipynb"
    source = (ROOT / "practices/p05-predictive-control/g1_flip.ipynb").read_text()
    assert "class Planner" in source
    assert "def backward" in source
    assert "mujoco.batch" in source
    assert "github.com/kevinzakka/mjbatch" in source


def test_native_batch_matches_single_simulation():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body><joint type="slide"/>'
        '<geom size=".1" mass="1"/></body></worldbody></mujoco>')
    reference = mujoco.MjData(model)
    reference.qvel[0] = 0.4
    batch = Batch(model, nsim=2, nthread=1)
    batch.bind("qvel")[:, 0] = [0.4, -0.2]
    reference_controls = np.zeros(model.nu)
    for i in range(2):
        state = mujoco.MjData(model)
        state.qvel[0] = batch.bind("qvel")[i, 0]
        state.ctrl[:] = reference_controls
        mujoco.mj_step(model, state)
        if i == 0:
            mujoco.mj_step(model, reference)
    batch.step()
    np.testing.assert_array_equal(batch.bind("qpos")[0], reference.qpos)
    assert batch.bind("qpos").shape == (2, 1)
