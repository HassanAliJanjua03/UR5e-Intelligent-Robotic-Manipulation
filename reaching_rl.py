"""Optional Gymnasium reaching baseline (not a grasping environment)."""
import argparse
from pathlib import Path
import gymnasium as gym
from gymnasium import spaces
import numpy as np
import mujoco as mj
from lab import load
from engineering_lab import collisions

class UR5eReach(gym.Env):
    def __init__(self):
        self.m,self.d=load();self.s=self.m.site('attachment_site').id;self.home=self.d.qpos.copy();self.center=self.d.site_xpos[self.s].copy();self.action_space=spaces.Box(-1,1,(6,),dtype=np.float32);self.observation_space=spaces.Box(-np.inf,np.inf,(15,),dtype=np.float32);self.goal=self.center.copy();self.steps=0
    def obs(self):return np.r_[self.d.qpos,self.d.qvel,self.goal-self.d.site_xpos[self.s]].astype(np.float32)
    def reset(self,seed=None,options=None):
        super().reset(seed=seed);mj.mj_resetDataKeyframe(self.m,self.d,self.m.key('home').id);mj.mj_forward(self.m,self.d);self.goal=self.center+self.np_random.uniform(-.045,.045,3);self.steps=0;return self.obs(),{}
    def step(self,action):
        # Bounded position increments around current state, applied through original servos.
        self.d.ctrl[:]=np.clip(self.d.qpos+.04*np.clip(action,-1,1),self.m.actuator_ctrlrange[:,0],self.m.actuator_ctrlrange[:,1]);hit=False
        for _ in range(max(1,round(.04/self.m.opt.timestep))):
            mj.mj_step(self.m,self.d);mj.mj_forward(self.m,self.d)
            if collisions(self.m,self.d):hit=True;break
        self.steps+=1;dist=float(np.linalg.norm(self.goal-self.d.site_xpos[self.s]));success=dist<.012;reward=-dist-.002*float(np.sum(np.square(action)))+float(success)-float(hit)*2
        return self.obs(),reward,bool(success or hit),bool(self.steps>=200),{'distance_m':dist,'is_success':bool(success and not hit),'collision':hit}

def main():
    p=argparse.ArgumentParser();p.add_argument('--train',type=int,default=0);p.add_argument('--evaluate',action='store_true');a=p.parse_args();env=UR5eReach();from stable_baselines3.common.env_checker import check_env;check_env(env);print('Gymnasium API check passed.')
    from stable_baselines3 import PPO
    out=Path(__file__).resolve().parent/'results'/'engineering';out.mkdir(parents=True,exist_ok=True)
    if a.train>0:
        agent=PPO('MlpPolicy',env,seed=42,verbose=1);agent.learn(a.train);agent.save(str(out/'ppo_reach'))
    if a.evaluate:
        agent=PPO.load(str(out/'ppo_reach'));success=[]
        for seed in range(1000,1020):
            obs,_=env.reset(seed=seed);done=False
            while not done:
                act,_=agent.predict(obs,deterministic=True);obs,_,term,trunc,info=env.step(act);done=term or trunc
            success.append(info['is_success'])
        print('Held-out success:',sum(success),'/',len(success))
    env.close()
if __name__=='__main__':main()
