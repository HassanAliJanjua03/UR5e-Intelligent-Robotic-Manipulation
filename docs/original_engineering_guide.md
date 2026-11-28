# UR5e engineering extension

Add these files to the existing `UR5e_MuJoCo_Lab` directory alongside `lab.py`. Do not replace or re-download your working robot. Use CMD from that directory.

## Setup and experiments

```bat
python -m pip install numpy scipy matplotlib imageio imageio-ffmpeg
python engineering_math.py
python engineering_lab.py verify
python engineering_lab.py ik
python engineering_lab.py dynamics
python engineering_lab.py workspace --samples 3000
python engineering_lab.py motion --controller servo --video
python engineering_lab.py motion --controller pd --headless
python engineering_lab.py motion --controller pid --headless
python engineering_lab.py motion --controller computed --headless
python engineering_results.py
```

All plots, logs, metrics and video appear in `results/engineering`. On a graphics/FFmpeg error, omit `--video` and record the working viewer with Windows+Alt+R instead. If a collision is detected, the demo rejects the sampled path or stops simulation; choose smaller or different joint targets. If FK verification fails, inspect the installed upstream revision before using the independent kinematics for control.

## 1. DH and forward kinematics

Standard DH uses `Rz(theta) Tz(d) Tx(a) Rx(alpha)`. The nominal manufacturer's table and model-derived table are in `engineering_math.py` (metres/radians). Menagerie rounds dimensions: d1=.163, a2=-.425, a3=-.392, d4=.134, d5=.100, d6=.100. These match the reviewed upstream XML's attachment_site frame; the installed revision is tested using 32 poses. `verify` prints the six transforms and compares the independent position, orientation and geometric Jacobian against MuJoCo. Manufacturer nominal zero-pose position: (-.8172,-.2329,.0628) m. Model-derived zero-pose: (-.817,-.234,.063) m. Zero pose is a mathematical example, not a recommended movement target.

## 2. Inverse kinematics

```bat
python engineering_lab.py ik
python engineering_lab.py motion --ik-target --video
```

Default goal is a small displacement from the actual home flange with the same orientation. `--xyz X Y Z` specifies metres; `--rpy R P Y` specifies fixed-axis XYZ Euler angles in degrees. The solver uses a world-frame rotation-vector residual and damped geometric Jacobian, clamps joint limits and backtracks. It is local and can fail, even for reachable poses. No target is saved on failed validation (an earlier saved target may remain). Motion checks the sampled path before executing. 

## 3. Jacobian and workspace

Jv_i = z_(i-1) cross (p_e-p_(i-1)); Jw_i = z_(i-1). The verify output includes minimum singular value of the scaled Jacobian diag(1,1,1,.25,.25,.25) J. Translation and rotation are weighted to avoid an arbitrary mixed-unit comparison. A small singular value indicates loss of dexterity. Workspace is a deterministic Monte Carlo point sample, filtered for touching/penetrating modeled geoms; it is not an exhaustive workspace or continuous collision guarantee.

## 4. Dynamics and controllers

M(q) qdd + b(q,qd) = tau + tau_passive + tau_contact. At rest b is gravity. At nonzero speed b-g is the Coriolis/centrifugal vector. The script prints and saves the inertia, gravity, velocity-dependent bias, and unconstrained inverse torque. Built-in servo is the upstream position actuator; PD/PID and computed torque use ideal direct generalized torques with original actuator force limits and original actuators disabled. PD/PID also include bias and passive-force compensation; PID integral is bounded. Computed torque uses M(q)(qdd_ref+Kp e+Kd edot)+b-tau_passive. Gains are illustrative, not hardware-certified. Compare only identical completed runs. The mechanical work metric is integral of sum |tau_i qdot_i|, not electrical energy.

## 5. Motion and recording

Quintic rest-to-rest profiles: h(s)=10s^3-15s^4+6s^5. Default moves between home and two small offsets. `--duration 5` changes seconds per segment. `--angles` accepts 6 absolute joint angles (degrees). Example: run `verify` to find home angles, then change J1 by 10 degrees. `--video` writes a 720p MP4 from the fixed overview camera; `--headless` skips the interactive viewer, but video still requires an OpenGL context. Paths are sampled at 101 points per segment and checked again during integration; no continuous collision guarantee. Videos/logs are overwritten per controller, so rename files you want to retain.

## 6. Vision and interactive motion

Use existing `python capture_camera.py` for RGB/depth and `python ur5e_motion_studio.py` if you installed the earlier control panel. For machine vision, next add calibrated image-to-world mapping and verify reprojection before attempting grasping.

## 7. Optional reinforcement learning

```bat
python -m pip install gymnasium stable-baselines3
python reaching_rl.py
python reaching_rl.py --train 50000
python reaching_rl.py --evaluate
```

The starter Gymnasium environment has six bounded action components, 15 observation components (joint position, velocity, target position error), a small random reaching goal near home, contact termination and distance-based reward. PPO training and evaluation happen on your machine, and no success rate is claimed. This is reaching, not pick-and-place. Use a Python version supported by PyTorch/SB3 if installation fails. The RL environment is optional and does not affect the core experiments.

## 8. Next stages not implemented

- Robotiq 2F-85 physical gripper integration (mounting transform, actuator mapping, joint coupling, contacts, and updated kinematic tool offset).
- Table, objects, grasp verification, pick-and-place, and full collision-aware planning (e.g. RRT-Connect).
- Camera calibration, object detection, visual servoing, grasp learning and domain randomization.

## Portfolio and verification

Keep screenshots, measured plots, logs and recorded videos. Document upstream model revision in `models/ur5e/UPSTREAM.json`, preserve upstream license and distinguish your control/analysis work from the existing robot model. Add only experiments you personally run and understand to your CV. Independent numerical tests passed during package creation; MuJoCo, graphics, and RL execution still need local validation.

Sources: [Universal Robots DH parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/), [Menagerie UR5e](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e), [MuJoCo API](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html).
