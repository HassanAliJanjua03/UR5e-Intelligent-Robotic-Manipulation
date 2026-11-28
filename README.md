<div align="center">

# UR5e | From Kinematics to Motion Control

**A six-axis robotics engineering project in MuJoCo**

`Python` · `MuJoCo` · `Robotics` · `Nonlinear Control` · `RGB-D` · `Reinforcement Learning`

UR5e in the simulation laboratory (original media awaiting upload)

*Actual frame from the recorded computed-torque simulation — not an illustration or a stock image.*

Watch computed-torque motion (pending upload) · Watch servo motion (pending upload) · Technical notes (pending upload) · Results and datasets (pending upload)

</div>

> **Publication status:** This is the initial online release. Core code and numerical summaries are being published separately from the original mesh, graph, video and dataset files. Those assets remain in the full prepared archive; media is not replaced with compressed previews.

## Why I worked on this project

I wanted to go beyond making a robot move in a simulator. As a mechatronics and robotics student, I wanted to understand the relationship between the mathematical model of a manipulator, its physical behaviour and the performance of its controller. I used the six-axis Universal Robots UR5e as the platform for exploring those relationships.

The project starts with a Denavit–Hartenberg model built independently of MuJoCo, checks the kinematic calculations against the simulator, and progresses to numerical inverse kinematics, robot dynamics and closed-loop joint control. The goal is to make the entire workflow reproducible: define a motion, execute it in physics simulation, collect data and evaluate the results.

This repository uses the original [MuJoCo Menagerie UR5e model](https://github.com/google-deepmind/mujoco_menagerie/tree/79a68d43c43bf2a2b281495be4c0fe7759506db2/universal_robots_ur5e), rather than claiming to have designed the industrial robot itself. The accompanying learning lab, mathematical calculations, controllers and analysis are the focus of the project.

## Results at a glance

| 32 configurations | 0.0186 mm | 6 axes |
| :---: | :---: | :---: |
| Independent FK checked against MuJoCo | Computed-torque Cartesian RMSE, in the recorded simulation | Joint positions, velocities and torques logged |

The computed-torque run recorded **0.00155° joint RMSE** and a maximum Cartesian error of **0.0411 mm**. These are simulation results, not physical robot accuracy specifications.

## 01 · Robot model and laboratory

The fixed-base UR5e has six revolute joints: shoulder pan, shoulder lift, elbow and three wrist joints. Its MJCF description includes visual meshes, collision geometries, inertias, damping, joint limits and original position actuators. The custom laboratory adds an overview camera, lighting, floor and virtual sensors. All kinematic calculations use the upstream `attachment_site` (flange); a gripper TCP is not included.

Recorded servo movement (original media awaiting upload)

The architecture follows a conventional robotics feedback loop:

```mermaid
flowchart LR
    A[Desired pose or joint angles] --> B[IK / joint waypoints]
    B --> C[Quintic trajectory]
    C --> D[Servo / PD / PID / computed torque]
    D --> E[MuJoCo UR5e]
    E --> F[Joint states and flange pose]
    F --> D
    F --> G[CSV logs and plots]
    E --> H[RGB-D and MP4]
```

## 02 · Denavit–Hartenberg modelling and forward kinematics

I used the standard DH convention, with angles in radians internally and linear dimensions in metres. The manufacturer nominal dimensions and the rounded Menagerie dimensions are maintained separately in [`engineering_math.py`](engineering_math.py).

| Joint | Variable | Nominal a (mm) | Nominal d (mm) | Twist α (°) | Menagerie a / d (mm) |
|---|---|---:|---:|---:|---:|
| 1 | θ₁ | 0 | 162.5 | +90 | 0 / 163 |
| 2 | θ₂ | -425 | 0 | 0 | -425 / 0 |
| 3 | θ₃ | -392.2 | 0 | 0 | -392 / 0 |
| 4 | θ₄ | 0 | 133.3 | +90 | 0 / 134 |
| 5 | θ₅ | 0 | 99.7 | -90 | 0 / 100 |
| 6 | θ₆ | 0 | 99.6 | 0 | 0 / 100 |

$$ A_i = R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i) $$

$$ {}^0T_6(q)=\prod_{i=1}^{6}A_i(q_i)=\begin{bmatrix}R&p\\0&1\end{bmatrix} $$

At the mathematical zero configuration, nominal FK gives `[-817.2, -232.9, 62.8] mm` and the model-specific FK gives `[-817, -234, 63] mm`. The zero pose is a mathematical reference, not a recommended motion target.

### Independent verification

| Metric across 32 saved poses | Maximum discrepancy |
|---|---:|
| Manufacturer nominal position vs. MuJoCo | 1.1358 mm |
| Model-specific position vs. MuJoCo | 4.65 × 10⁻¹³ mm |
| Model-specific orientation | 6.43 × 10⁻¹⁶ rad |
| Geometric Jacobian component difference | 1.23 × 10⁻¹⁵ |

The model-specific agreement is at floating-point precision; the nominal DH difference is consistent with the differing dimensions. This checks model consistency, not accuracy against a physical robot. Raw FK validation data (pending upload).

## 03 · Inverse kinematics, Jacobian and singularities

The numerical solver uses a world-frame rotation-vector residual, damped least squares, joint-limit clamping and backtracking. The geometric Jacobian maps joint velocities to flange twist:

$$ \dot{x}=J(q)\dot{q},\qquad \Delta q=J_w^T(J_wJ_w^T+\lambda^2I)^{-1}e_w $$

The subscript w denotes the orientation-weighted Jacobian and residual. For singularity analysis, the minimum singular value of the scaled Jacobian is recorded; it falls near zero at the zero configuration.

A saved IK example targets **(0.300, 0.300, 0.500) m** with fixed-axis XYZ Euler angles **(0°, 90°, 0°)**. The solution stored in the experiment is:

| J1 | J2 | J3 | J4 | J5 | J6 |
|---:|---:|---:|---:|---:|---:|
| -145.507° | -91.254° | 119.896° | -208.642° | -124.493° | 90.000° |

[Saved target and solution](results/engineering/ik_target.json). Recomputing the model-specific FK from the saved joint angles gives a position residual of approximately 0.000020 mm; this is a numerical pose residual, not an achieved dynamic tracking error. A local IK solution alone does not establish a collision-free trajectory.

## 04 · Dynamics and trajectory generation

The simulation extracts the joint-space mass matrix, gravity and velocity-dependent bias forces. A saved dynamics experiment includes the inertia matrix and the unconstrained inverse-dynamics torque for an example acceleration. The mass matrix is symmetric positive definite at the sampled pose.

$$ M(q)\ddot q+b(q,\dot q)=\tau+\tau_{passive}+\tau_{contact} $$

Smooth rest-to-rest motion is generated with quintic polynomials:

$$ q_d(t)=q_0+(q_f-q_0)(10s^3-15s^4+6s^5),\qquad s=t/T $$

The profile gives zero reference velocity and acceleration at both endpoints. The script checks joint limits and discrete path samples for contact, then checks contact during integration. This is not a continuous collision guarantee or a general obstacle planner.

Saved dynamics data (pending upload) · Trajectory and controller implementation (pending upload)

## 05 · Closed-loop control and performance

The built-in servo is the upstream position actuator. The custom PD/PID and computed-torque strategies apply idealized generalized torques, with the original actuators disabled and the original force limits retained. PD/PID also include bias and passive-force compensation; the integral term is bounded. Computed torque additionally uses the mass matrix and reference acceleration.

$$ \tau=M(q)(\ddot q_d+K_pe+K_d\dot e)+b(q,\dot q)-\tau_{passive} $$

### Matched-trajectory experiment

I compared the three custom controllers using their recorded common joint reference: 650 samples per run at 20 ms logging intervals. Their time grids and six reference-angle columns match exactly. The results are calculated from the original CSV logs.

| Controller | Joint RMSE (°) | Cartesian RMSE (mm) | Max error (mm) | Peak torque (Nm) | Absolute work (J) |
|---|---:|---:|---:|---:|---:|
| PD | 0.03106 | 0.62123 | 1.70922 | 23.7327 | 28.8904 |
| PID | 0.03117 | 0.61503 | 1.61944 | 23.7328 | 28.8907 |
| **Computed torque** | **0.00155** | **0.01857** | **0.04107** | 23.7311 | 28.8523 |

Matched controller comparison (original media awaiting upload)

The model-based controller tracks the reference more closely in this particular simulation, with similar peak torque. PID only slightly improves Cartesian RMSE relative to PD; adding an integral term does not automatically make every metric better. All three logs report zero sampled contacts and zero saturated samples. The work metric is the integral of absolute joint mechanical power, not electrical energy.

### Separate servo demonstration

The servo log has 550 samples and ends at 10.98 s, while the other logs end at 12.98 s. Its reference also differs. The servo result (0.79286° joint RMSE, 14.47223 mm Cartesian RMSE, 21.7788 Nm peak torque) is therefore presented as a separate experiment, not evidence of a fair four-controller ranking.

### Original engineering plots

Computed-torque joint tracking (original media awaiting upload)

| Cartesian trajectory | Tracking error |
|---|---|
| Computed trajectory (original media awaiting upload) (pending upload) | Computed error (original media awaiting upload) (pending upload) |

Computed-torque joint torques (original media awaiting upload)

The prepared archive retains all original plots at their native resolution; the original media and full datasets are pending transfer to this repository.

| Controller | Joint tracking | Torque | 3D trajectory | Error | CSV / video |
|---|---|---|---|---|---|
| Servo | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | CSV (pending upload) · MP4 (pending upload) |
| PD | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | CSV (pending upload) |
| PID | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | CSV (pending upload) |
| Computed torque | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | PNG (pending upload) | CSV (pending upload) · MP4 (pending upload) |

[Full recorded metrics](results/engineering/controller_comparison.csv) · Coordinated joint-motion log (pending upload)

## 06 · Virtual sensing and reinforcement learning

The overview camera captures RGB and metric depth information. The recorded RGB and depth images are original outputs, not generated visuals; the files are pending transfer. Raw depth is stored as a NumPy array for later perception experiments.

| RGB image | Depth preview |
|---|---|
| RGB image (original media awaiting upload) | Depth preview (original media awaiting upload) |

Metric depth array (pending upload) · Capture script (pending upload)

A Gymnasium reaching environment is also included. Its six bounded actions command small joint-position increments; its 15-component observation contains joint positions, velocities and goal-relative flange position. The archive contains a saved PPO checkpoint, but no held-out evaluation log or success-rate evidence. It is an experimental reaching baseline, not a trained grasping system.

Environment (pending upload) · Checkpoint (pending upload)

## Reproduce the experiments

For this initial online version, download the pinned robot model using the setup command below. The full prepared archive also contains the original model and license. Use a fresh Python virtual environment with MuJoCo-compatible dependencies; Python 3.12 is a reasonable starting point if available. The uploaded PPO checkpoint reports Python 3.15.2 and SB3 2.9.2, so model compatibility may require that environment.

```bat
python -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
python setup_model.py --ref 79a68d43c43bf2a2b281495be4c0fe7759506db2
python validate.py
python engineering_math.py
python engineering_lab.py verify
python lab.py --mode coordinated
```

To repeat the matching control comparison:

```bat
python engineering_lab.py motion --controller pd --headless
python engineering_lab.py motion --controller pid --headless
python engineering_lab.py motion --controller computed --video
python engineering_results.py
```

**Back up `results/` before running.** The original scripts overwrite same-named outputs. For a fair servo comparison, also run `python engineering_lab.py motion --controller servo --duration 4 --headless` with the same default trajectory; this is a proposed new experiment, not the archived servo result. Video and RGB-D rendering need working OpenGL. See the full experiment guide (pending upload) for all commands.

## Repository map

```text
.
├── models/ur5e/             # Pinned upstream MJCF, meshes and license
├── lab_scene.xml            # Custom simulation scene source
├── lab.py                   # Basic motion and sensor logging
├── engineering_math.py      # Independent DH, FK, IK, Jacobian, quintic
├── engineering_lab.py       # Validation, dynamics and controllers
├── engineering_results.py   # Measured data plots and metrics
├── reaching_rl.py           # Experimental PPO reaching environment
├── capture_camera.py        # RGB and depth capture
├── results/                 # Original numerical logs, plots and videos
├── media/                   # Actual video frames and vector comparison
├── docs/                    # Technical method and experiment guide
├── requirements.txt
└── requirements-rl.txt
```

## What I would improve next

- Save and analyse a reproducible workspace point cloud; the sampling implementation is present but no workspace output was supplied.
- Repeat all four controllers with the same trajectory, then vary payload, speed and gains to test robustness.
- Integrate a Robotiq gripper, calibrated tool frame and contact-aware pick-and-place.
- Use RGB-D observations for object localization and evaluate the PPO policy on held-out seeds.

The current work is simulation-only. Full collision-aware motion planning, physical hardware tests, visual servoing and grasping are not claimed as completed.

## Credits and references

**Portfolio:** Hassan Ali Janjua · Mechatronics and Robotics · [GitHub](https://github.com/HassanAliJanjua03)

- Robot model: [Google DeepMind MuJoCo Menagerie, UR5e](https://github.com/google-deepmind/mujoco_menagerie/tree/79a68d43c43bf2a2b281495be4c0fe7759506db2/universal_robots_ur5e), upstream commit `79a68d43c43bf2a2b281495be4c0fe7759506db2`. The upstream BSD-3-Clause notice is retained in the prepared archive at models/ur5e/LICENSE (pending upload); see model provenance (pending upload).
- [Universal Robots — DH parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)
- [MuJoCo documentation](https://mujoco.readthedocs.io/en/stable/) · [Gymnasium](https://gymnasium.farama.org/) · [Stable-Baselines3](https://stable-baselines3.readthedocs.io/)

Project scripts and documentation were developed with AI assistance as part of the learning workflow. The archived simulation results are from the supplied project files. No claim is made to authorship of the upstream robot geometry or its physical design. A repository-wide license for original material has not been selected; the upstream license remains in force for upstream assets.
