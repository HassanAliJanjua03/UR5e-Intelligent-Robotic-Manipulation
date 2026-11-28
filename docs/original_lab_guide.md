# UR5e Robotics Lab | MuJoCo

An engineering learning project for modelling, controlling and analyzing the six-axis Universal Robots UR5e in MuJoCo. The physical robot description comes from Google DeepMind's MuJoCo Menagerie; this repository adds a laboratory scene, motion generators, Jacobian-based inverse kinematics, instrumentation and analysis scripts. This is a simulation-only study, not a certified digital twin or a controller for real hardware.

## Quick start (Windows CMD)

Extract the project, open its folder in File Explorer, type `cmd` in the address bar, and run:

```bat
python -m pip install -r requirements.txt
python setup_model.py
python validate.py
python lab.py --mode coordinated
```

The setup script needs internet access to GitHub. It downloads only the original UR5e folder (including meshes and license), records the upstream commit in `models/ur5e/UPSTREAM.json`, and copies the lab scene alongside the original XML. It does not need a GitHub account or Git. If the folder already exists, move it aside before fetching again. Alternatively download the official Menagerie repository, copy its `universal_robots_ur5e` directory to `models/ur5e` and copy `lab_scene.xml` into it. Preserve its license and record its commit if known.

If installing libraries fails under your current Python version, use a supported 64-bit Python interpreter (for example 3.12) in a separate virtual environment. There is no need to uninstall your existing Python or MuJoCo.

## Experiments

```bat
python -m mujoco.viewer --mjcf=models/ur5e/scene.xml
python inspect_model.py
python lab.py --mode joint --duration 24
python lab.py --mode coordinated --duration 24
python lab.py --mode ik --duration 30
python lab.py --mode ik --duration 30 --gravity-comp
python analyze.py results/ik.csv
python analyze.py results/ik_comp.csv
python capture_camera.py
```

The original viewer exposes the native controls; use the Control panel to vary the six actuator setpoints (radians), and reset to the `home` keyframe before experimenting. Start with small motions. The scripted viewer closes after the specified simulated duration. For fast numerical experiments without a GUI, add `--headless`. Closing the GUI early retains the samples already written. Each mode overwrites its CSV by default; use `--output results/my_trial.csv` to preserve repeated experiments. Camera capture needs a functioning graphics/OpenGL context.

| File | Role |
| --- | --- |
| `setup_model.py` | Downloads original robot assets and records provenance |
| `lab_scene.xml` | Custom lighting, floor, camera and virtual sensors |
| `inspect_model.py` | FK, Jacobian, inertia matrix, bias force and sensor inspection |
| `lab.py` | Individual joint motion, coordinated motion, fixed-orientation Cartesian IK, optional bias compensation, logging |
| `analyze.py` | Joint tracking, torque, trajectory, Jacobian singular value, RMS metrics |
| `capture_camera.py` | RGB and metric depth capture |
| `validate.py` | Local basic model and numerical checks |

## Method

The supplied robot uses position servos with proportional and velocity feedback and force limits from the upstream model. Joint references are sent in radians. A damped least-squares Cartesian pose solver runs on a separate data instance: it uses the site Jacobian and bounded joint updates to track a small circular flange path near home while holding orientation approximately fixed. Optional feedforward offsets the commanded angle by the bias torque divided by the actuator's proportional gain. This is specific to the upstream direct-drive position actuator model; it does not eliminate actuator saturation, velocity feedback or all dynamic tracking error.

The target is the upstream `attachment_site` (flange), not a calibrated gripper TCP. The IK algorithm is local, not a global motion planner or a collision avoidance algorithm. The singular value uses orientation weighting and is not a dimensionless manipulability measure. Contact count includes all contacts, not just undesirable collisions. Camera and sensor outputs are ideal simulated data unless noise and calibration are added. Joint actuator torques are generalized forces, not measured hardware currents.

## Learning roadmap and extensions

1. **MJCF and native viewer:** inspect body hierarchy, axes, collision meshes, inertia, units, defaults and actuators. Identify differences between visual and collision geometry.
2. **Kinematics:** derive DH or product-of-exponentials FK independently; compare to the MuJoCo flange pose. Check the Jacobian using finite differences (`validate.py`). Study singularities and IK convergence.
3. **Dynamics and controls:** study M(q), bias torque, gravity, energy, tracking error and saturation. Compare baseline and bias feedforward. Implement and evaluate a separate torque-control model with appropriate actuator definitions, PD/PID and computed-torque control.
4. **Trajectory planning:** replace the sinusoidal paths with cubic/quintic waypoint profiles, enforce velocity limits, and add collision checks and an obstacle planner.
5. **Manipulation:** integrate the separately licensed Robotiq 2F-85, add a table and objects, implement approach/grasp/lift/place and contact-aware success criteria. This is not included in the starter.
6. **Vision:** use the supplied camera; add wrist RGB-D, camera intrinsics/extrinsics, projection and object localization. Then control the arm using estimated object pose.
7. **Learning:** define a Gymnasium reaching or grasping environment with action/observation spaces, reward, reset and termination. Compare a classical controller with PPO or SAC, reporting success across seeds. Add domain randomization as an experiment; real-world transfer requires actual hardware validation.

## Results — complete after running

Do not invent metrics. Record MuJoCo and Python versions, upstream commit, timestep, trajectory, controller settings, seed if relevant and exact command.

| Metric | Baseline IK | Bias compensation |
| --- | --- | --- |
| Cartesian RMS (mm) | Not measured | Not measured |
| Joint RMS (deg), each axis | Not measured | Not measured |
| Peak torque (N m), each axis | Not measured | Not measured |
| IK convergence fraction | Not measured | Not measured |
| Contact samples | Not measured | Not measured |

After running, add screenshots, plots and a short demonstration video to `media/`. Explain your own modifications and actual findings. The `.gitignore` excludes downloaded model meshes and raw generated logs to keep the repository lightweight. Add selected results or media explicitly if desired.

## Attribution

- Robot model: [Google DeepMind MuJoCo Menagerie — Universal Robots UR5e](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e). The upstream robot model is BSD-3-Clause; retain the upstream license if redistributing its files.
- Physics engine: [MuJoCo](https://mujoco.org/).
- Documentation: [Python API](https://mujoco.readthedocs.io/en/stable/python.html), [MJCF reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html).

## Verification status

The starter code and XML were checked for syntax/structure during preparation. The actual upstream model download and MuJoCo runtime checks must be performed locally; no simulation results or performance claims are supplied. Choose a license for your own additions before public distribution.
