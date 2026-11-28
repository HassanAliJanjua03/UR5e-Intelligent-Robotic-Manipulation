"""Plot measured logs and compare controllers. No simulated data is fabricated."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent/'results'/'engineering'

def main():
    summary=[]
    for name in ['servo','pd','pid','computed']:
        path=ROOT/f'{name}.csv'
        if not path.exists():continue
        d=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True))
        if len(d)<2: print('Skipping incomplete log:',path);continue
        mat=lambda p:np.column_stack([d[f'{p}{i+1}'] for i in range(6)])
        t=d['time_s']; q,ref=np.rad2deg(mat('q_rad_')),np.rad2deg(mat('ref_rad_')); torque=mat('torque_Nm_'); dq=mat('dq_rad_s_');p=np.column_stack([d[f'{a}_m'] for a in 'xyz']);target=np.column_stack([d[f'target_{a}_m'] for a in 'xyz']);e=np.linalg.norm(p-target,axis=1)*1000
        summary.append([name,len(t),t[-1],np.sqrt(np.mean((q-ref)**2)),np.sqrt(np.mean(e**2)),np.max(e),np.max(abs(torque)),np.trapezoid(np.sum(abs(torque*dq),axis=1),t),np.mean(d['saturated']),np.max(d['contacts'])])
        fig,axes=plt.subplots(3,2,figsize=(11,8),sharex=True)
        for i,ax in enumerate(axes.flat):ax.plot(t,ref[:,i],'--',label='Reference');ax.plot(t,q[:,i],label='Actual');ax.set(ylabel=f'J{i+1} (deg)',xlabel='Time (s)');ax.grid(alpha=.2)
        axes[0,0].legend();fig.suptitle(f'{name}: joint tracking');fig.tight_layout();fig.savefig(ROOT/f'{name}_tracking.png',dpi=180);plt.close(fig)
        fig,ax=plt.subplots(figsize=(9,5));ax.plot(t,torque);ax.legend([f'J{i+1}' for i in range(6)]);ax.set(xlabel='Time (s)',ylabel='Joint torque (Nm)',title=f'{name}: joint torque');ax.grid(alpha=.2);fig.tight_layout();fig.savefig(ROOT/f'{name}_torque.png',dpi=180);plt.close(fig)
        fig=plt.figure();ax=fig.add_subplot(projection='3d');ax.plot(*target.T,'--',label='Reference');ax.plot(*p.T,label='Actual');ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)',title=f'{name}: flange trajectory');ax.legend();fig.savefig(ROOT/f'{name}_trajectory.png',dpi=180);plt.close(fig)
        fig,ax=plt.subplots();ax.plot(t,e);ax.set(xlabel='Time (s)',ylabel='Position error (mm)',title=f'{name}: Cartesian tracking error');fig.tight_layout();fig.savefig(ROOT/f'{name}_error.png',dpi=180);plt.close(fig)
    if not summary:raise SystemExit('Run engineering_lab.py motion first.')
    fields=['controller','samples','last_time_s','joint_rmse_deg','cartesian_rmse_mm','max_cartesian_error_mm','peak_abs_torque_Nm','abs_mechanical_work_J','saturated_sample_fraction','max_contacts'];
    with (ROOT/'controller_comparison.csv').open('w',newline='') as f:w=csv.writer(f);w.writerow(fields);w.writerows(summary)
    for r in summary:print(dict(zip(fields,r)))
    print('Compare only completed runs of the same trajectory and duration.')
if __name__=='__main__':main()
