"""Native MuJoCo reference for one physics-parity case.

    tools/physics/.venv/bin/python -I tools/physics/native_reference.py .cache/physics-cases/<case_id>

Reads case.json beside the exported scene (tools/physics/export-case.mjs), replays
the recorded start state and control schedule with the pip mujoco package pinned in
requirements.txt, and writes test/fixtures/physics/<case_id>.json.

Besides the trajectory it records a sensitivity baseline: the same run with qpos
nudged by 1e-12 in four directions (all up, all down, two seeded random sign
patterns), keeping the largest distance from the reference at each sample.
Contact-rich scenes amplify any difference, so "how far apart are two native runs
that differ by a rounding error" is the honest yardstick for "how far apart may WASM
and native be". The parity test allows 10x that, never less than 1e-9.

The baseline is kept separately for the robot's dofs and for everything after them
(props, room objects): resting contact chatter makes the props far more sensitive
than a position-controlled arm, and one combined number hid the arm's behaviour.
"""

import json
import pathlib
import sys

import mujoco
import numpy as np

NUDGE = 1e-12
REPO = pathlib.Path(__file__).resolve().parents[2]


def mass_properties(model):
    """Per body: mass, COM and the full inertia tensor in the body frame. Frame-
    independent; matches massProperties() in parityCase.mjs."""
    out = []
    for b in range(model.nbody):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, model.body_iquat[b])
        R = R.reshape(3, 3)
        tensor = R @ np.diag(model.body_inertia[b]) @ R.T
        out.append({
            "name": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b),
            "mass": float(model.body_mass[b]),
            "com": [float(v) for v in model.body_ipos[b]],
            "tensor": [float(v) for v in tensor.ravel()],
        })
    return out


def inject_wasm_inertials(model, compiled):
    """Step with the inertials the WASM build compiled, so step parity compares
    stepping and nothing else. Compile differences are reported separately."""
    model.body_mass[:] = compiled["body_mass"]
    model.body_ipos[:] = np.reshape(compiled["body_ipos"], (-1, 3))
    model.body_iquat[:] = np.reshape(compiled["body_iquat"], (-1, 4))
    model.body_inertia[:] = np.reshape(compiled["body_inertia"], (-1, 3))
    model.body_invweight0[:] = np.reshape(compiled["body_invweight0"], (-1, 2))
    model.dof_invweight0[:] = compiled["dof_invweight0"]


def run(model, case, nudge=None):
    data = mujoco.MjData(model)
    s = case["state"]
    data.time = s["time"]
    data.qpos[:] = s["qpos"]
    data.qvel[:] = s["qvel"]
    if s["act"]:
        data.act[:] = s["act"]
    data.ctrl[:] = s["ctrl"]
    data.qacc_warmstart[:] = s["qacc_warmstart"]
    if nudge is not None:
        data.qpos[:] += nudge
    # No mj_forward here: mj_step runs it, from the recorded warm start, exactly as
    # the WASM side does. An extra forward pass would replace the warm start.
    steps, stride, every = case["steps"], case["stride"], case["ctrlEvery"]
    schedule = case["schedule"]
    qpos, qvel = [], []
    for i in range(steps):
        if i % every == 0:
            data.ctrl[:] = schedule[i // every]
        mujoco.mj_step(model, data)
        if (i + 1) % stride == 0:
            qpos.append(data.qpos.copy())
            qvel.append(data.qvel.copy())
    return np.array(qpos), np.array(qvel)


def main():
    case_dir = pathlib.Path(sys.argv[1]).resolve()
    case = json.loads((case_dir / "case.json").read_text())
    model = mujoco.MjModel.from_xml_path(str(case_dir / case["entry"]))
    if abs(model.opt.timestep - case["timestep"]) > 0:
        raise SystemExit(f"timestep mismatch: native {model.opt.timestep}, case {case['timestep']}")
    if (model.nq, model.nv, model.nu) != (case["nq"], case["nv"], case["nu"]):
        raise SystemExit("model size differs from the WASM build's; not the same scene")

    native_mass = mass_properties(model)
    inject_wasm_inertials(model, case["wasmCompiled"])

    qpos, qvel = run(model, case)
    nq_r, nv_r = case["split"]["nqRobot"], case["split"]["nvRobot"]
    rng = np.random.default_rng(1)
    nudges = [np.full(model.nq, NUDGE), np.full(model.nq, -NUDGE)]
    nudges += [NUDGE * rng.choice([-1.0, 1.0], size=model.nq) for _ in range(2)]
    zeros = np.zeros(len(qpos))
    sens = {"robotQpos": zeros.copy(), "robotQvel": zeros.copy(), "restQpos": zeros.copy(), "restQvel": zeros.copy()}
    for nudge in nudges:
        nq_, nv_ = run(model, case, nudge)
        dq, dv = np.abs(nq_ - qpos), np.abs(nv_ - qvel)
        sens["robotQpos"] = np.maximum(sens["robotQpos"], dq[:, :nq_r].max(axis=1) if nq_r else zeros)
        sens["robotQvel"] = np.maximum(sens["robotQvel"], dv[:, :nv_r].max(axis=1) if nv_r else zeros)
        sens["restQpos"] = np.maximum(sens["restQpos"], dq[:, nq_r:].max(axis=1) if model.nq > nq_r else zeros)
        sens["restQvel"] = np.maximum(sens["restQvel"], dv[:, nv_r:].max(axis=1) if model.nv > nv_r else zeros)
    # Two identical runs must agree exactly, or the baseline above is noise.
    again_q, _ = run(model, case)
    if not np.array_equal(again_q, qpos):
        raise SystemExit("native MuJoCo is not deterministic on this case; a reference is meaningless")

    out = {
        "schema": 1,
        "id": case["id"],
        "mujocoVersion": mujoco.mj_versionString(),
        "wasmVersionAtExport": case.get("wasmVersion"),
        "envId": case["envId"],
        "envVersion": case["envVersion"],
        "robot": case["robot"],
        "hashes": case["hashes"],
        "timestep": case["timestep"],
        "steps": case["steps"],
        "stride": case["stride"],
        "nudge": NUDGE,
        "nudgeDirections": len(nudges),
        "split": case["split"],
        "nativeMassProperties": native_mass,
        "stepsWithWasmInertials": True,
        "samples": [
            {
                "step": (k + 1) * case["stride"],
                "qpos": [float(x) for x in qpos[k]],
                "qvel": [float(x) for x in qvel[k]],
                "sens": {key: float(val[k]) for key, val in sens.items()},
            }
            for k in range(len(qpos))
        ],
    }
    dest = REPO / "test" / "fixtures" / "physics" / f"{case['id']}.json"
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(out, separators=(",", ":")) + "\n")
    print(
        f"{case['id']}: MuJoCo {out['mujocoVersion']}, {len(qpos)} samples; a 1e-12 nudge grows to "
        f"robot {sens['robotQpos'].max():.2e} / rest {sens['restQpos'].max():.2e} in qpos -> {dest.relative_to(REPO)}"
    )


if __name__ == "__main__":
    main()
