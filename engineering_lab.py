"""UR5e engineering experiments using the existing lab.py and official meshes."""
import argparse, csv, json, time, contextlib
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from engineering_math import NOMINAL,MENAGERIE,frames,fk,jacobian,ik,error,quintic
from lab import load
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results'/'engineering'

def pose(d,s):
    T=np.eye(4); T[:3,3]=d.site_xpos[s]; T[:3,:3]=d.site_xmat[s].reshape(3,3); return T

def mass(m,d):
    M=np.zeros((m.nv,m.nv))
    try: mj.mj_fullM(m,d,M)
    except TypeError: mj.mj_fullM(m,M,d.qM)
    return M

def mjjac(m,d,s):
    jp,jr=np.zeros((3,m.nv)),np.zeros((3,m.nv)); mj.mj_jacSite(m,d,jp,jr,s); return np.vstack([jp,jr])

def setq(m,d,q):
    d.qpos[:]=q; d.qvel[:]=0; mj.mj_forward(m,d)

def collisions(m,d):
    # Exclude positive-gap proximity contacts. Any penetrating/touching pair is flagged.
    return [(mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,int(c.geom1)) or str(c.geom1),mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,int(c.geom2)) or str(c.geom2)) for c in d.contact[:d.ncon] if c.dist<=0]

def verify(m,d,s):
    rng=np.random.default_rng(42); home=d.qpos.copy(); rows=[]
    for i,q in enumerate([home,np.zeros(6)]+[np.clip(home+rng.uniform(-.5,.5,6),m.jnt_range[:,0],m.jnt_range[:,1]) for _ in range(30)]):
        setq(m,d,q); actual=pose(d,s); en=error(fk(q,NOMINAL),actual); em=error(fk(q),actual)
        J=jacobian(q); Jm=mjjac(m,d,s)
        rows.append([i,*np.rad2deg(q),1000*np.linalg.norm(en[:3]),1000*np.linalg.norm(em[:3]),np.linalg.norm(em[3:]),np.max(abs(J-Jm)),np.linalg.svd(np.diag([1,1,1,.25,.25,.25])@J,compute_uv=False)[-1]])
    with (OUT/'fk_validation.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['sample',*[f'q{i+1}_deg' for i in range(6)],'nominal_error_mm','model_error_mm','orientation_error_rad','jacobian_max_error','weighted_sigma_min']);w.writerows(rows)
    setq(m,d,home)
    print('Six individual DH matrices at home:')
    F=frames(home)
    for i in range(6): print(f'T{i+1}:\n',np.linalg.solve(F[i],F[i+1]))
    print('DH FK:\n',fk(home));print('MuJoCo FK:\n',pose(d,s));print('DH Jacobian:\n',jacobian(home))
    arr=np.array(rows);print('Maximum nominal FK error (mm):',arr[:,7].max());print('Maximum model FK error (mm):',arr[:,8].max());print('Maximum orientation error (rad):',arr[:,9].max());print('Maximum Jacobian component error:',arr[:,10].max())
    assert arr[:,8].max()<.01 and arr[:,9].max()<1e-5 and arr[:,10].max()<1e-5, 'Model revision/frame differs from derived DH table. Check upstream XML before continuing.'
    print('PASS: DH and simulator agree within thresholds. Data:',OUT/'fk_validation.csv')

def inverse(m,d,s,a):
    home=d.qpos.copy(); target=pose(d,s)
    if a.xyz is not None: target[:3,3]=a.xyz
    else: target[:3,3]+=np.array([.025,0,.025])
    if a.rpy is not None: target[:3,:3]=Rotation.from_euler('xyz',a.rpy,degrees=True).as_matrix()
    q,ok,it=ik(target,home,m.jnt_range); print('Target T:\n',target,'\nJoint angles (deg):',np.rad2deg(q),'\nConverged:',ok,'iterations:',it)
    setq(m,d,q); e=error(pose(d,s),target); print('Simulator residual: position mm',1000*np.linalg.norm(e[:3]),'orientation deg',np.rad2deg(np.linalg.norm(e[3:])))
    print('Contacts at target:',collisions(m,d)); setq(m,d,home)
    if not ok or np.linalg.norm(e[:3])>1e-4 or np.linalg.norm(e[3:])>1e-3: raise SystemExit('Target did not pass IK validation; no trajectory saved.')
    (OUT/'ik_target.json').write_text(json.dumps({'q_deg':np.rad2deg(q).tolist(),'target':target.tolist()},indent=2)); print('Saved IK target; use motion --ik-target to execute it.')

def dynamics(m,d):
    q=d.qpos.copy(); M=mass(m,d); g=d.qfrc_bias.copy(); d.qvel[:]=np.array([.2,-.3,.1,.15,-.2,.1]);mj.mj_forward(m,d); b=d.qfrc_bias.copy(); qdd=np.array([.1,.2,-.2,.1,.1,.2]);tau=M@qdd+b-d.qfrc_passive
    print('M(q):\n',M,'\nEigenvalues:',np.linalg.eigvalsh(M),'\nGravity g(q):',g,'\nC(q,dq)dq:',b-g,'\nUnconstrained inverse torque M*qdd+b-passive:',tau)
    assert np.allclose(M,M.T) and np.min(np.linalg.eigvalsh(M))>0
    np.savez(OUT/'dynamics.npz',q=q,M=M,gravity=g,coriolis_centrifugal=b-g,qdd=qdd,unconstrained_tau=tau)

def workspace(m,d,s,n):
    import matplotlib.pyplot as plt
    rng=np.random.default_rng(42); points=[]
    for q in rng.uniform(m.jnt_range[:,0],m.jnt_range[:,1],size=(n,6)):
        setq(m,d,q)
        if not collisions(m,d): points.append(d.site_xpos[s].copy())
    pts=np.asarray(points).reshape(-1,3); np.savetxt(OUT/'workspace.csv',pts,delimiter=',',header='x_m,y_m,z_m',comments='')
    fig=plt.figure(); ax=fig.add_subplot(projection='3d'); ax.scatter(*pts.T,s=2,alpha=.3);ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)',title='Sampled workspace (contact-free poses)');fig.savefig(OUT/'workspace.png',dpi=180);plt.close(fig);print(len(pts),'accepted samples of',n,'; discrete pose samples, not collision-free paths.')

def motion(m,d,s,a):
    home=d.qpos.copy(); limits=m.jnt_range.copy(); T=a.duration
    if a.ik_target:
        target=np.deg2rad(json.loads((OUT/'ik_target.json').read_text())['q_deg']); waypoints=[home,target,home]
    elif a.angles is not None: waypoints=[home,np.deg2rad(a.angles),home]
    else: waypoints=[home,home+np.deg2rad([20,12,-15,10,12,25]),home+np.deg2rad([-20,-10,12,-12,-12,-25]),home]
    if not np.all(np.isfinite(waypoints)) or np.any(np.array(waypoints)<limits[:,0]) or np.any(np.array(waypoints)>limits[:,1]): raise SystemExit('Waypoint outside joint limits.')
    scratch=mj.MjData(m)
    for q0,q1 in zip(waypoints[:-1],waypoints[1:]):
        for t in np.linspace(0,T,101):
            q,_,_=quintic(q0,q1,t,T);setq(m,scratch,q)
            if collisions(m,scratch): raise SystemExit(f'Sampled path contact: {collisions(m,scratch)}. Choose other angles. No continuous collision guarantee.')
    tau_lim=np.max(np.abs(m.actuator_forcerange),axis=1).copy()
    if a.controller!='servo':
        # Original servos disabled; direct generalized torque is an idealized research actuator.
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_ACTUATION)
    dt=m.opt.timestep; kp=np.array([90,120,100,35,30,25]);kd=np.array([20,25,20,7,6,5]);integ=np.zeros(6)
    renderer=writer=None
    if a.video:
        import imageio.v2 as imageio
        renderer=mj.Renderer(m,height=720,width=1280);writer=imageio.get_writer(str(OUT/f'{a.controller}.mp4'),fps=30,codec='libx264',macro_block_size=16)
    if a.headless: mgr=contextlib.nullcontext(None)
    else:
        import mujoco.viewer as viewer
        mgr=viewer.launch_passive(m,d)
    rows=[]; nextframe=0; nextlog=0; total=T*(len(waypoints)-1)+1; wall=time.perf_counter(); stopped=False
    try:
        with mgr as v:
            if v:
                with v.lock(): v.cam.lookat[:]=[0,0,.4];v.cam.distance=1.8;v.cam.azimuth=130;v.cam.elevation=-22
            while d.time<total and (v is None or v.is_running()):
                t=d.time; seg=min(int(t/T),len(waypoints)-2);qref,vref,aref=quintic(waypoints[seg],waypoints[seg+1],min(t-seg*T,T),T)
                mj.mj_forward(m,d); err=qref-d.qpos; ve=vref-d.qvel
                if a.controller=='servo': d.ctrl[:]=np.clip(qref,m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1]); torque=d.qfrc_actuator.copy();sat=np.any(np.abs(torque)>=tau_lim-1e-6)
                else:
                    if a.controller=='computed': raw=mass(m,d)@(aref+50*err+14*ve)+d.qfrc_bias-d.qfrc_passive
                    else:
                        if a.controller=='pid': integ=np.clip(integ+err*dt,-.3,.3)
                        raw=kp*err+kd*ve+(8*integ if a.controller=='pid' else 0)+d.qfrc_bias-d.qfrc_passive
                    torque=np.clip(raw,-tau_lim,tau_lim);sat=np.any(raw!=torque);d.qfrc_applied[:]=torque
                if a.controller=='servo':
                    mj.mj_forward(m,d);torque=d.qfrc_actuator.copy();sat=np.any(np.abs(torque)>=tau_lim-1e-6)
                if t>=nextlog-1e-9:
                    rows.append([t,*qref,*d.qpos,*d.qvel,*torque,*d.site_xpos[s],*fk(qref)[:3,3],len(collisions(m,d)),int(sat)]);nextlog+=.02
                if collisions(m,d): print('Stopped at contact:',collisions(m,d));stopped=True;break
                if renderer and t>=nextframe-1e-9:
                    renderer.update_scene(d,camera='overview');writer.append_data(renderer.render());nextframe+=1/30
                if v and int(t/dt)%max(1,round(1/60/dt))==0:v.sync()
                mj.mj_step(m,d)
                if not np.isfinite(d.qpos).all():raise RuntimeError('Nonfinite state')
                if v:
                    delay=wall+d.time-time.perf_counter()
                    if delay>0:time.sleep(delay)
    finally:
        if writer:writer.close()
        if renderer:renderer.close()
        path=OUT/f'{a.controller}.csv'
        with path.open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['time_s',*[f'{p}{i+1}' for p in ['ref_rad_','q_rad_','dq_rad_s_','torque_Nm_'] for i in range(6)],'x_m','y_m','z_m','target_x_m','target_y_m','target_z_m','contacts','saturated']);w.writerows(rows)
        print('Saved',path,'samples:',len(rows),'complete:',not stopped and d.time>=total)
    
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('experiment',choices=['verify','ik','dynamics','workspace','motion']);p.add_argument('--xyz',nargs=3,type=float);p.add_argument('--rpy',nargs=3,type=float);p.add_argument('--angles',nargs=6,type=float);p.add_argument('--ik-target',action='store_true');p.add_argument('--controller',choices=['servo','pd','pid','computed'],default='servo');p.add_argument('--duration',type=float,default=4);p.add_argument('--samples',type=int,default=3000);p.add_argument('--headless',action='store_true');p.add_argument('--video',action='store_true');a=p.parse_args()
    if a.duration<=0 or not np.isfinite(a.duration) or a.samples<=0:p.error('Positive finite duration and sample count required')
    OUT.mkdir(parents=True,exist_ok=True);m,d=load();s=m.site('attachment_site').id
    if a.experiment=='verify':verify(m,d,s)
    elif a.experiment=='ik':inverse(m,d,s,a)
    elif a.experiment=='dynamics':dynamics(m,d)
    elif a.experiment=='workspace':workspace(m,d,s,a.samples)
    else:motion(m,d,s,a)
if __name__=='__main__':main()
