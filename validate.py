"""Local verification: model topology, finite-difference Jacobian and short simulation."""
import numpy as np
import mujoco as mj
from lab import load, pose, ik

m,d=load(); s=m.site('attachment_site').id
q0=d.qpos.copy(); p0,R0=pose(d,s)
J=np.zeros((3,m.nv)); Jr=np.zeros_like(J)
mj.mj_jacSite(m,d,J,Jr,s)
fd=np.zeros_like(J); eps=1e-6
for i in range(m.nv):
    d.qpos[:]=q0; d.qpos[i]+=eps; mj.mj_forward(m,d); plus=d.site_xpos[s].copy()
    d.qpos[:]=q0; d.qpos[i]-=eps; mj.mj_forward(m,d); minus=d.site_xpos[s].copy()
    fd[:,i]=(plus-minus)/(2*eps)
err=np.max(np.abs(fd-J)); print('Max translational Jacobian finite-difference error:',err)
assert err<1e-5, 'Jacobian verification failed'
q,ok=ik(m,mj.MjData(m),s,q0,p0+np.array([.01,0,.01]),R0)
print('Small Cartesian displacement IK converged:',ok)
assert ok, 'IK did not converge; inspect model pose and solver settings'
mj.mj_resetDataKeyframe(m,d,m.key('home').id); mj.mj_forward(m,d)
for _ in range(round(2/m.opt.timestep)):
    mj.mj_step(m,d)
assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
print('Two-second home simulation finite; joint deviation (deg):',np.rad2deg(d.qpos-q0))
print('PASS: basic model, translational Jacobian, local IK and integration checks.')
