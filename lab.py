"""UR5e laboratory: joint motion, Cartesian IK, dynamics and data logging."""
import argparse
import csv
from pathlib import Path
import time
import contextlib
import numpy as np
import mujoco as mj

ROOT = Path(__file__).resolve().parent
MODEL = ROOT / 'models' / 'ur5e' / 'lab_scene.xml'
JOINTS = ('shoulder_pan_joint','shoulder_lift_joint','elbow_joint','wrist_1_joint','wrist_2_joint','wrist_3_joint')


def load():
    if not MODEL.exists():
        raise SystemExit('Run python setup_model.py first.')
    m = mj.MjModel.from_xml_path(str(MODEL))
    d = mj.MjData(m)
    assert (m.nq, m.nv, m.nu) == (6,6,6), 'Expected fixed-base six-axis UR5e'
    for i, name in enumerate(JOINTS):
        j = m.joint(name).id
        assert m.jnt_qposadr[j] == i and m.jnt_dofadr[j] == i
        assert m.actuator_trnid[i,0] == j
    mj.mj_resetDataKeyframe(m, d, m.key('home').id)
    mj.mj_forward(m, d)
    return m, d


def pose(d, site):
    return d.site_xpos[site].copy(), d.site_xmat[site].reshape(3,3).copy()


def rotation_error(current, desired):
    # Local small-angle orientation error, expressed in world coordinates.
    return 0.5 * sum(np.cross(current[:,i], desired[:,i]) for i in range(3))


def ik(m, scratch, site, seed, target, rotation):
    """Damped least squares, joint limits, and a bounded iteration count."""
    q = seed.copy()
    jp, jr = np.zeros((3,m.nv)), np.zeros((3,m.nv))
    for _ in range(35):
        scratch.qpos[:] = q
        scratch.qvel[:] = 0
        mj.mj_forward(m, scratch)
        p, R = pose(scratch, site)
        ep, er = target-p, rotation_error(R, rotation)
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 1e-3:
            return q, True
        mj.mj_jacSite(m, scratch, jp, jr, site)
        # Orientation weighted relative to translation (metres/radians).
        J = np.vstack((jp, 0.25*jr))
        e = np.r_[ep, 0.25*er]
        dq = J.T @ np.linalg.solve(J @ J.T + 0.015**2*np.eye(6), e)
        q = np.clip(q + np.clip(dq, -0.10, 0.10), m.jnt_range[:,0]+1e-4, m.jnt_range[:,1]-1e-4)
    return q, False


def reference(mode, t, home):
    if mode == 'joint':
        # One axis at a time; each 4 s segment begins/ends at home.
        q = home.copy()
        j = int(t//4) % 6
        q[j] += np.deg2rad(22)*(1-np.cos(2*np.pi*(t%4)/4))/2
        return q
    if mode == 'coordinated':
        amp = np.deg2rad([22,15,20,20,15,30])
        return home + amp*np.sin(2*np.pi*t/8)*min(t/2,1.0)
    return home.copy()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode', choices=['joint','coordinated','ik','home'], default='coordinated')
    p.add_argument('--duration', type=float, default=24.0)
    p.add_argument('--headless', action='store_true')
    p.add_argument('--gravity-comp', action='store_true', help='Optional bias-torque feedforward via servo setpoint offset')
    p.add_argument('--output', type=Path, default=None)
    a = p.parse_args()
    if a.duration <= 0 or not np.isfinite(a.duration): p.error('duration must be positive and finite')
    m,d = load(); scratch = mj.MjData(m)
    site = m.site('attachment_site').id
    home = d.qpos.copy(); center, R0 = pose(d, site)
    qref = home.copy(); target = center.copy(); converged = True
    out = a.output or ROOT/'results'/f'{a.mode}{"_comp" if a.gravity_comp else ""}.csv'
    out.parent.mkdir(parents=True, exist_ok=True)
    fields = ['time_s'] + [f'{prefix}{i+1}' for prefix in ('ref_rad_','q_rad_','dq_rad_s_','torque_Nm_') for i in range(6)] + ['x_m','y_m','z_m','target_x_m','target_y_m','target_z_m','contacts','ik_converged','kinetic_J','potential_J','jac_min_sv']
    # Turn on energy calculation explicitly.
    m.opt.enableflags |= int(mj.mjtEnableBit.mjENBL_ENERGY)
    mj.mj_forward(m,d)
    dt = m.opt.timestep
    # Controller/log sample intervals are expressed in physics steps.
    control_stride = max(1, round(0.02/dt)); render_stride = max(1, round(1/60/dt))
    if a.headless:
        manager = contextlib.nullcontext(None)
    else:
        import mujoco.viewer as viewer
        manager = viewer.launch_passive(m,d)
    print(f'Mode: {a.mode}; dt={dt:g}s; home flange={center}; logging to {out}')
    with manager as v, out.open('w',newline='') as f:
        writer = csv.writer(f); writer.writerow(fields)
        if v:
            with v.lock():
                v.cam.lookat[:] = [0,0,0.5]; v.cam.distance = 1.7
                v.cam.azimuth = 130; v.cam.elevation = -22
        step = 0; wall = time.perf_counter()
        while d.time < a.duration and (v is None or v.is_running()):
            t = d.time
            if step % control_stride == 0:
                if a.mode == 'ik':
                    # Small circle passing through home; fixed flange orientation.
                    phase = 2*np.pi*t/10
                    target = center + np.array([0.045*np.sin(phase), 0, 0.045*(1-np.cos(phase))])
                    qref, converged = ik(m,scratch,site,qref,target,R0)
                else:
                    qref = reference(a.mode,t,home)
                qref = np.clip(qref,m.jnt_range[:,0],m.jnt_range[:,1])
            ctrl = qref.copy()
            if a.gravity_comp:
                # For this upstream direct-drive position actuator only: kp*(ctrl-q)-kd*dq.
                ctrl += d.qfrc_bias / m.actuator_gainprm[:,0]
            d.ctrl[:] = np.clip(ctrl,m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1])
            mj.mj_step(m,d)
            # Refresh derived quantities at the integrated state for consistent logs.
            if step % control_stride == 0:
                mj.mj_forward(m,d)
                jp,jr = np.zeros((3,m.nv)),np.zeros((3,m.nv))
                mj.mj_jacSite(m,d,jp,jr,site)
                singular = np.linalg.svd(np.vstack((jp,0.25*jr)),compute_uv=False)[-1]
                p_actual = d.site_xpos[site].copy()
                p_target = target if a.mode == 'ik' else np.full(3,np.nan)
                writer.writerow([d.time,*qref,*d.qpos,*d.qvel,*d.qfrc_actuator,*p_actual,*p_target,d.ncon,int(converged),d.energy[1],d.energy[0],singular])
            if not np.all(np.isfinite(d.qpos)) or not np.all(np.isfinite(d.qvel)):
                raise RuntimeError('Non-finite simulation state')
            if v and step % render_stride == 0:
                v.sync()
            if v:
                delay = wall+d.time-time.perf_counter()
                if delay > 0: time.sleep(delay)
            step += 1
    print('Finished. Analyze with python analyze.py', out)

if __name__ == '__main__':
    main()
