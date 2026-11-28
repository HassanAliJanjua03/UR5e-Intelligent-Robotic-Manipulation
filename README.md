<div align="center">

# UR5e — Intelligent Robotic Manipulation

**6-DOF kinematics · Robot dynamics · Advanced motion control · MuJoCo**

![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)
![MuJoCo](https://img.shields.io/badge/MuJoCo-173B56?style=flat-square)
![NumPy](https://img.shields.io/badge/NumPy-013243?style=flat-square&logo=numpy&logoColor=white)
![Robotics](https://img.shields.io/badge/Robotics-008B95?style=flat-square)

<img src="media/ur5e_simulation.png" alt="UR5e during my recorded MuJoCo simulation" width="100%">

[**Computed-torque motion — MP4**](results/engineering/computed.mp4) · [**Servo motion — MP4**](results/engineering/servo.mp4) · [**Results**](results/engineering/) · [**Run the project**](#run-the-project)

</div>

## About the project

I started this project to understand what happens between commanding a robotic arm and seeing it reach its desired position. Using the UR5e model in MuJoCo, I worked through the complete motion-control workflow: mathematical modelling, kinematics, trajectory generation, physics simulation and controller evaluation.

The part I found particularly interesting was comparing the same trajectory under PD, PID and computed-torque control. Rather than judging the motion visually, I recorded joint angles, torques and flange positions, then used the data to compare tracking performance.

| 6 revolute joints | 32 FK validation poses | 0.01857 mm Cartesian RMSE | 0.00155° joint RMSE |
| :---: | :---: | :---: | :---: |
| UR5e | DH model vs. MuJoCo | Computed torque | Computed torque |

## Simulation demonstrations

| Position servo | Computed-torque controller |
| :---: | :---: |
| [![Recorded servo motion](media/servo_motion.png)](results/engineering/servo.mp4) | [![Recorded computed torque motion](media/ur5e_simulation.png)](results/engineering/computed.mp4) |
| [Watch / download original MP4](results/engineering/servo.mp4) | [Watch / download original MP4](results/engineering/computed.mp4) |

## Robot and joint configuration

<div align="center">
<img src="media/ur5e_model.png" alt="Original UR5e model rendered in MuJoCo Menagerie" width="85%">
<br><em>UR5e model render — Google DeepMind MuJoCo Menagerie</em>
</div>

The robot has six independently actuated revolute joints. I use the flange (`attachment_site`) as the end-effector frame; a separate gripper has not been integrated.

![Six joint positions and recorded inverse-kinematics angles](media/ur5e_joint_configuration.svg)

The illustrated target is the saved IK solution for position **(0.300, 0.300, 0.500) m** and XYZ Euler orientation **(0°, 90°, 0°)**. The source values are available in [`ik_target.json`](results/engineering/ik_target.json).

| Axis | Joint | Home (°) | IK target (°) |
|---|---|---:|---:|
| J1 | Shoulder pan | -90 | -145.507 |
| J2 | Shoulder lift | -90 | -91.254 |
| J3 | Elbow | 90 | 119.896 |
| J4 | Wrist 1 | -90 | -208.642 |
| J5 | Wrist 2 | -90 | -124.493 |
| J6 | Wrist 3 | 0 | 90.000 |

## Mathematical modelling

### Denavit–Hartenberg parameters

I used the standard DH convention, keeping the manufacturer's nominal dimensions and the rounded Menagerie dimensions separate. This makes the comparison with the simulator meaningful.

| Joint | θ | a (mm) | d (mm) | α (°) | Menagerie a / d (mm) |
|---|---|---:|---:|---:|---:|
| J1 | θ₁ | 0 | 162.5 | +90 | 0 / 163 |
| J2 | θ₂ | -425 | 0 | 0 | -425 / 0 |
| J3 | θ₃ | -392.2 | 0 | 0 | -392 / 0 |
| J4 | θ₄ | 0 | 133.3 | +90 | 0 / 134 |
| J5 | θ₅ | 0 | 99.7 | -90 | 0 / 100 |
| J6 | θ₆ | 0 | 99.6 | 0 | 0 / 100 |

### Forward and inverse kinematics

The homogeneous transformation for each link is:

$$ A_i = R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i) $$

$$ {}^0T_6(q)=\prod_{i=1}^{6}A_i(q_i)=\begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix} $$

The geometric Jacobian relates joint velocities to the Cartesian twist. I used an orientation-weighted damped least-squares method with joint-limit clamping and backtracking for numerical IK:

$$ \dot{x}=J(q)\dot{q},\qquad \Delta q=J_w^T(J_wJ_w^T+\lambda^2I)^{-1}e_w $$

### Kinematic validation

| Maximum discrepancy across 32 saved poses | Result |
|---|---:|
| Nominal DH position vs. MuJoCo | 1.1358 mm |
| Menagerie DH position vs. MuJoCo | 4.65 × 10⁻¹³ mm |
| Orientation | 6.43 × 10⁻¹⁶ rad |
| Jacobian component difference | 1.23 × 10⁻¹⁵ |

The model-specific DH formulation agrees with MuJoCo at floating-point precision. This is a consistency check between mathematical models, not the physical accuracy of a real UR5e. The smallest weighted Jacobian singular value is also evaluated to identify near-singular configurations.

[Mathematical implementation](engineering_math.py) · [Raw validation results](results/engineering/fk_validation.csv)

## Robot dynamics and motion control

The motion is governed by the manipulator equation:

$$ M(q)\ddot q+b(q,\dot q)=\tau+\tau_{passive}+\tau_{contact} $$

I used quintic trajectories to achieve rest-to-rest motion with zero reference velocity and acceleration at the endpoints:

$$ q_d(t)=q_0+(q_f-q_0)(10s^3-15s^4+6s^5),\qquad s=t/T $$

```mermaid
flowchart LR
    A[Target pose or angles] --> B[IK / joint waypoints]
    B --> C[Quintic trajectory]
    C --> D[Controller]
    D --> E[MuJoCo UR5e]
    E --> F[Joint states and flange pose]
    F --> D
    F --> G[CSV logs and plots]
```

Four control strategies are available: the original MuJoCo position servo, PD, PID and computed torque. The custom torque controllers use idealized joint torques with actuator limits. The computed-torque law includes the joint-space mass matrix and bias terms:

$$ \tau=M(q)(\ddot q_d+K_pe+K_d\dot e)+b(q,\dot q)-\tau_{passive} $$

[Controller and trajectory code](engineering_lab.py) · [Saved inertia matrix and dynamics data](results/engineering/dynamics.npz)

## Experimental results

### Controller comparison

PD, PID and computed torque were tested against the same six-joint reference trajectory (650 samples per run, 20 ms logging interval).

| Controller | Joint RMSE (°) | Cartesian RMSE (mm) | Max error (mm) | Peak torque (Nm) |
|---|---:|---:|---:|---:|
| PD | 0.03106 | 0.62123 | 1.70922 | 23.7327 |
| PID | 0.03117 | 0.61503 | 1.61944 | 23.7328 |
| **Computed torque** | **0.00155** | **0.01857** | **0.04107** | 23.7311 |

![Cartesian tracking RMSE from the matched experiments](media/controller_comparison.svg)

Computed torque reduced Cartesian tracking error by approximately 97% relative to PD on this simulation, with similar peak torque. The original servo run is a separate demonstration: it used a different trajectory and duration, so I have not included it in the matched comparison.

### Joint-angle tracking

![Reference and actual joint angles for all six axes](results/engineering/computed_tracking.png)

### Torque and Cartesian tracking

![Six-axis torque measurements](results/engineering/computed_torque.png)

| Flange trajectory | Cartesian tracking error |
| :---: | :---: |
| [![3D flange trajectory](results/engineering/computed_trajectory.png)](results/engineering/computed_trajectory.png) | [![Cartesian tracking error](results/engineering/computed_error.png)](results/engineering/computed_error.png) |

### Full experiment gallery

Click any graph to view its original resolution. Each controller has a joint-angle plot, torque plot, 3D flange trajectory and Cartesian error plot.

<details>
<summary><b>Position servo</b> — four recorded plots</summary>

![servo joint angles](results/engineering/servo_tracking.png)

![servo joint torques](results/engineering/servo_torque.png)

| Flange trajectory | Cartesian tracking error |
| :---: | :---: |
| [![servo trajectory](results/engineering/servo_trajectory.png)](results/engineering/servo_trajectory.png) | [![servo error](results/engineering/servo_error.png)](results/engineering/servo_error.png) |

[Raw time-series data](results/engineering/servo.csv)

</details>

<details open>
<summary><b>PD control</b> — four recorded plots</summary>

![pd joint angles](results/engineering/pd_tracking.png)

![pd joint torques](results/engineering/pd_torque.png)

| Flange trajectory | Cartesian tracking error |
| :---: | :---: |
| [![pd trajectory](results/engineering/pd_trajectory.png)](results/engineering/pd_trajectory.png) | [![pd error](results/engineering/pd_error.png)](results/engineering/pd_error.png) |

[Raw time-series data](results/engineering/pd.csv)

</details>

<details>
<summary><b>PID control</b> — four recorded plots</summary>

![pid joint angles](results/engineering/pid_tracking.png)

![pid joint torques](results/engineering/pid_torque.png)

| Flange trajectory | Cartesian tracking error |
| :---: | :---: |
| [![pid trajectory](results/engineering/pid_trajectory.png)](results/engineering/pid_trajectory.png) | [![pid error](results/engineering/pid_error.png)](results/engineering/pid_error.png) |

[Raw time-series data](results/engineering/pid.csv)

</details>

[Complete controller metrics (CSV)](results/engineering/controller_comparison.csv)

## RGB-D sensing and reinforcement learning

I also explored MuJoCo's virtual camera and metric depth output. The RGB-D data provides a starting point for future perception and manipulation experiments.

| RGB camera output | Depth preview |
| :---: | :---: |
| ![RGB camera output](results/camera_rgb.png) | ![Depth preview](results/camera_depth_preview.png) |

[Capture script](capture_camera.py) · [Metric depth array](results/camera_depth_m.npy)

The project includes a Gymnasium reaching environment and a saved PPO checkpoint. The observation includes joint positions, velocities and goal-relative position. This is an experimental reaching baseline; a held-out success rate has not yet been established.

[RL environment](reaching_rl.py) · [Saved PPO checkpoint](results/engineering/ppo_reach.zip)

## Run the project

```bat
git clone https://github.com/HassanAliJanjua03/UR5e-Intelligent-Robotic-Manipulation.git
cd UR5e-Intelligent-Robotic-Manipulation
python -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
python setup_model.py --ref 79a68d43c43bf2a2b281495be4c0fe7759506db2
python validate.py
python engineering_math.py
python engineering_lab.py verify
```

The official robot assets are installed locally under `models/ur5e/` by the setup script. Back up `results/` before running the experiments to preserve the original logs and recordings.

```bat
python lab.py --mode coordinated
python engineering_lab.py ik --xyz 0.3 0.3 0.5 --rpy 0 90 0
python engineering_lab.py motion --controller computed --video
python engineering_results.py
python capture_camera.py
```

[Full experiment guide](docs/engineering.md)

## Next steps

I would like to extend this project with gripper integration, object localization, pick-and-place, and a more complete evaluation of the learned reaching policy. I also want to test the controllers with varied payloads and speeds, rather than only one reference trajectory.

## References

- [UR5e model — MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/79a68d43c43bf2a2b281495be4c0fe7759506db2/universal_robots_ur5e) · [Upstream BSD-3-Clause license](docs/upstream_ur5e_license.txt)
- [Universal Robots — DH parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)
- [MuJoCo documentation](https://mujoco.readthedocs.io/en/stable/) · [Gymnasium](https://gymnasium.farama.org/) · [Stable-Baselines3](https://stable-baselines3.readthedocs.io/)

---

**Hassan Ali Janjua** · Mechatronics & Robotics · [GitHub](https://github.com/HassanAliJanjua03)

Open-source robot model. Results are from the recorded MuJoCo simulation.
