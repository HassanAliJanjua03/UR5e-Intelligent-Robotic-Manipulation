"""Plot measured simulation results and report numerical errors."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv', type=Path)
    a=p.parse_args()
    d=np.atleast_1d(np.genfromtxt(a.csv,delimiter=',',names=True))
    if len(d)<2: raise SystemExit('Need at least two recorded samples.')
    t=d['time_s']; folder=a.csv.parent/(a.csv.stem+'_plots'); folder.mkdir(exist_ok=True)
    q=np.column_stack([d[f'q_rad_{i}'] for i in range(1,7)])
    r=np.column_stack([d[f'ref_rad_{i}'] for i in range(1,7)])
    tau=np.column_stack([d[f'torque_Nm_{i}'] for i in range(1,7)])
    fig,axes=plt.subplots(3,2,figsize=(11,8),sharex=True)
    for i,ax in enumerate(axes.flat):
        ax.plot(t,np.rad2deg(r[:,i]),'--',label='Reference'); ax.plot(t,np.rad2deg(q[:,i]),label='Actual'); ax.set_title(f'Joint {i+1}'); ax.set_ylabel('Angle (deg)'); ax.grid(alpha=.25)
    axes[0,0].legend(); fig.supxlabel('Time (s)'); fig.tight_layout(); fig.savefig(folder/'joint_tracking.png',dpi=180)
    fig,ax=plt.subplots(figsize=(10,5)); ax.plot(t,tau); ax.legend([f'J{i}' for i in range(1,7)]); ax.set(xlabel='Time (s)',ylabel='Generalized actuator torque (N m)'); ax.grid(alpha=.25); fig.tight_layout(); fig.savefig(folder/'torque.png',dpi=180)
    fig=plt.figure(figsize=(7,6)); ax=fig.add_subplot(projection='3d'); ax.plot(d['x_m'],d['y_m'],d['z_m'],label='Actual'); valid=np.isfinite(d['target_x_m'])
    if valid.any():
        ax.plot(d['target_x_m'][valid],d['target_y_m'][valid],d['target_z_m'][valid],'--',label='Target')
        errors=np.column_stack([d[f'{k}_m'][valid]-d[f'target_{k}_m'][valid] for k in 'xyz']); print('Cartesian RMS error (mm):',1000*np.sqrt(np.mean(np.sum(errors**2,axis=1)))); print('IK convergence fraction:',d['ik_converged'][valid].mean())
    ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)'); ax.legend(); fig.tight_layout(); fig.savefig(folder/'trajectory.png',dpi=180)
    fig,ax=plt.subplots(figsize=(10,4)); ax.plot(t,d['jac_min_sv']); ax.set(xlabel='Time (s)',ylabel='Minimum weighted Jacobian singular value'); ax.grid(alpha=.25); fig.tight_layout(); fig.savefig(folder/'singularity.png',dpi=180)
    print('Joint RMS error (deg):',np.rad2deg(np.sqrt(np.mean((q-r)**2,axis=0))))
    print('Peak actuator torque (N m):',np.max(np.abs(tau),axis=0)); print('Samples with contacts:',np.count_nonzero(d['contacts'])); print('Plots:',folder)
    plt.show()

if __name__=='__main__': main()
