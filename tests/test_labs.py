from pathlib import Path
import numpy as np
import yaml
from forc import labs

ROOT=Path(__file__).resolve().parents[1]
def config(name):
    return yaml.safe_load((ROOT/"practices"/name/"config.yml").read_text())

def test_lqr_scalar_solution():
    K,P=labs.dlqr(np.ones((1,1)),np.ones((1,1)),np.ones((1,1)),np.ones((1,1)))
    assert np.allclose(P,(1+np.sqrt(5))/2)
    assert np.allclose(K,0.6180339887498949)

def test_robot_lqr_stabilizes():
    result,_=labs.lqr(config("p04-lqr"))
    for key in ("cartpole", "quadrotor", "quadrotor_high_effort_penalty"):
        r = result[key]
        assert r["equilibrium_acceleration"]<1e-10
        assert r["closed_loop_spectral_radius"]<1
        assert r["final_error"]<r["initial_error"]*0.01

    assert 10 < result["cartpole"]["first_requested_N"][0] < 11
    assert result["quadrotor"]["clipped_samples"] > result["quadrotor_high_effort_penalty"]["clipped_samples"]
    stance = result["go2_stance"]
    assert stance["closed_loop_spectral_radius"] <= 1 + 1e-8
    trials = stance["trials"]
    assert {(t["push_x_N"], t["push_y_N"]) for t in trials} == {(6, 0), (-6, 0), (0, 20), (0, -20)}
    for trial in trials:
        assert trial["front_feet_only"] and trial["min_clearance_cm"] > 90
        assert 0.5 < trial["peak_orientation_error_deg"] < 3
        assert trial["final_orientation_error_deg"] < 0.05
        assert 0 <= trial["final_COM_mm"] < 0.05 * trial["peak_COM_mm"]


def test_manipulator_torque_tracking_and_redundancy():
    result, _ = labs.manipulator(config("p03-manipulator"))
    assert result["pd"]["final_joint_error"] > 0.1
    assert result["gravity_pd"]["final_joint_error"] < 1e-4
    assert result["computed_torque"]["rms_joint_error"] < result["gravity_pd"]["rms_joint_error"]
    assert result["ur_pose"]["nullity"] == 0
    assert result["ur_pose"]["final_position_m"] < 1e-4
    assert result["ur_pose"]["final_rotation_rad"] < 1e-4
    hold, secondary = result["panda_hold"], result["panda_posture"]
    assert hold["joint_motion_rad"] < 1e-6
    assert secondary["nullity"] == 1 and secondary["joint_motion_rad"] > 0.4
    assert secondary["peak_position_m"] < 0.004 and secondary["peak_rotation_rad"] < 0.015
    assert result["panda_unprojected"]["peak_position_m"] > 3*secondary["peak_position_m"]
    assert secondary["saturation_fraction"] == 0

def test_predictive_constraints_and_reproducibility():
    cfg=config("p05-predictive-control"); cfg.update(steps=12,horizon=10,samples=32)
    first,_=labs.predictive(cfg); second,_=labs.predictive(cfg)
    assert first["mpc"]["height_violations"]==0
    assert first["mpc"]["solver_failures"]==0
    assert first["weighted_shooting"]["rms_height_error"]==second["weighted_shooting"]["rms_height_error"]

def test_dagger_aggregates_expert_labels():
    cfg=config("p06-imitation"); cfg.update(episodes=3,steps=30,rounds=2)
    result,_=labs.imitation(cfg)
    assert [r["expert_labels"] for r in result["iterations"]]==[90,180,270]
    assert all(np.isfinite(r["rollout_cost"]) for r in result["iterations"])

def test_imitation_comparison_waits_for_a_label_budget():
    import subprocess, sys
    completed = subprocess.run(
        [sys.executable, "practices/p06-imitation/run.py"],
        cwd=ROOT, capture_output=True, text=True, check=True)
    assert "label_budget" in completed.stdout
    assert "rollout_cost" not in completed.stdout
    assert config("p06-imitation")["label_budget"] is None

def test_locomotion_mask_waits_and_the_clip_matches_the_lecture():
    import importlib.util
    import subprocess
    import sys
    completed = subprocess.run(
        [sys.executable, "practices/p07-reinforcement-learning/run.py"],
        cwd=ROOT, capture_output=True, text=True, check=True)
    assert "bootstrap_mask" in completed.stdout
    assert "Step 1" not in completed.stdout
    spec = importlib.util.spec_from_file_location(
        "p07_ppo", ROOT / "practices/p07-reinforcement-learning/ppo.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.bootstrap_ready() is False
    assert sum(width for _, width in module.OBSERVATION) == 50
    assert np.isclose(module.clipped_surrogate(1.4, 1.0), 1.2)
    assert np.isclose(module.clipped_surrogate(1.4, -1.0), -1.4)
    reward = np.ones((2, 1))
    value = np.zeros((2, 1))
    alive = np.array([[0.0], [1.0]])
    advantage, _ = module.gae(reward, value, np.array([10.0]), alive)
    assert np.isclose(advantage[1, 0], 1 + 0.99 * 10)
    assert np.isclose(advantage[0, 0], 1.0)

def test_project_fields_stay_empty_until_the_student_fills_them():
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "p08_run", ROOT / "practices/p08-project/run.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    missing = module.missing_project_fields(config("p08-project"))
    assert missing == ["question", "baseline", "change", "failure_case"]
    filled = {"question": "recover", "baseline": "LQR", "change": "horizon", "failure_case": "hard push"}
    assert module.missing_project_fields(filled) == []
