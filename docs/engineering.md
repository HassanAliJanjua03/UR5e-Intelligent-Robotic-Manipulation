# Engineering lab guide

Run commands from the repository root in Windows CMD. Back up `results/` first: original experiment scripts overwrite same-named outputs.

## Setup

The initial online repository does not yet include all original mesh and result assets. To reproduce the experiments, install the pinned upstream model first:

```bat
python -m pip install -r requirements.txt
python setup_model.py --ref 79a68d43c43bf2a2b281495be4c0fe7759506db2
python validate.py
```

If the model directory is already present from the complete archive, skip the download step.

## Experiments

| Experiment | Command | Expected result |
|---|---|---|
| Native viewer | `python -m mujoco.viewer --mjcf=models/ur5e/scene.xml` | Manual actuator control |
| Model validation | `python validate.py` | Model and numerical checks |
| Independent math | `python engineering_math.py` | FK, Jacobian, local IK, endpoint tests |
| FK and Jacobian | `python engineering_lab.py verify` | `fk_validation.csv` |
| IK | `python engineering_lab.py ik --xyz 0.3 0.3 0.5 --rpy 0 90 0` | Saved solution if validation passes |
| Dynamics | `python engineering_lab.py dynamics` | `dynamics.npz` |
| Workspace | `python engineering_lab.py workspace --samples 10000` | Workspace CSV/PNG (not present in original archive) |
| Coordinated | `python lab.py --mode coordinated` | Joint logs |
| IK path | `python lab.py --mode ik` | Cartesian reference and logs |
| Servo | `python engineering_lab.py motion --controller servo --video` | CSV, MP4 |
| PD | `python engineering_lab.py motion --controller pd --headless` | CSV |
| PID | `python engineering_lab.py motion --controller pid --headless` | CSV |
| Computed torque | `python engineering_lab.py motion --controller computed --video` | CSV, MP4 |
| Plot results | `python engineering_results.py` | PNGs and comparison CSV |
| RGB-D | `python capture_camera.py` | RGB/depth preview and metric depth |

For exact joint commands use `python engineering_lab.py motion --angles -70 -80 100 -90 -80 30 --duration 5 --video`. This matches the approximate saved servo reference; it is not the common reference of the other three runs. For a previously saved IK goal use `python engineering_lab.py motion --ik-target --video`. An IK solution can be rejected by the sampled path check. Allow the run to finish, including MP4 finalization. If recording fails, try without `--video` and use the native viewer; if plotting is missing, run the analysis script separately. The source in the supplied archive requires `--video` explicitly and does not automatically call the plotting script.

## Numerical details and interpretation

The logs of PD, PID and computed torque have identical time and reference-angle columns. They include 650 samples (20 ms apart), with last logged time 12.98 s. The servo run has a different trajectory and 550 samples, ending at 10.98 s. Only compare matching runs. Controller values refer to simulated joint torque, not measured electrical current. The logged contact count is a discrete check, not a proof of collision safety. See the [archived controller metrics](../results/engineering/controller_comparison.csv).

## RL (optional)

```bat
python -m pip install -r requirements-rl.txt
python reaching_rl.py
python reaching_rl.py --train 50000
python reaching_rl.py --evaluate
```

The archived checkpoint reports Windows 10, Python 3.15.2, SB3 2.9.2, PyTorch 2.15.0+cpu, NumPy 2.5.5 and Gymnasium 1.4.0. Use a compatible environment. Load serialized models only from trusted sources. To retrain, back up any existing checkpoint first. Evaluation prints success on 20 held-out seeds, but no such evaluation result was supplied. Do not infer success from the existence of a checkpoint.

## Model provenance and verification

The original robot is from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/79a68d43c43bf2a2b281495be4c0fe7759506db2/universal_robots_ur5e). Keep its upstream license. Independent math tests were rerun during repository preparation. The actual MuJoCo runtime and RL training were not rerun in the packaging environment.
