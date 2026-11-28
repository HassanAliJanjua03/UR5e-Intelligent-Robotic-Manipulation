"""Inspect model data and calculate FK, Jacobian and joint-space inertia."""
import numpy as np
import mujoco as mj
from lab import load

m,d=load()
site=m.site('attachment_site').id
jp,jr=np.zeros((3,m.nv)),np.zeros((3,m.nv))
mj.mj_jacSite(m,d,jp,jr,site)
M=np.zeros((m.nv,m.nv))
# The API signature changed in some MuJoCo releases; support both.
try: mj.mj_fullM(m,d,M)
except TypeError: mj.mj_fullM(m,M,d.qM)
print('MuJoCo:',mj.__version__,'nq/nv/nu:',m.nq,m.nv,m.nu)
for i in range(m.njnt):
    print(m.joint(i).name,'range (deg):',np.rad2deg(m.jnt_range[i]),'actuator limits (N m):',m.actuator_forcerange[i])
print('Home q (deg):',np.rad2deg(d.qpos))
print('Flange position (m):',d.site_xpos[site]); print('Flange rotation matrix:\n',d.site_xmat[site].reshape(3,3))
print('6x6 Jacobian:\n',np.vstack((jp,jr)))
print('Joint-space inertia:\n',M); print('Bias torque at home (N m):',d.qfrc_bias)
for i in range(m.nsensor):
    s=m.sensor(i); print('Sensor:',s.name,'value:',d.sensordata[m.sensor_adr[i]:m.sensor_adr[i]+m.sensor_dim[i]])
