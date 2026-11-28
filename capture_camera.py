"""Capture RGB and metric depth from the custom fixed camera."""
from pathlib import Path
import numpy as np
import mujoco as mj
import matplotlib.pyplot as plt
from lab import load, ROOT

m,d=load(); out=ROOT/'results'; out.mkdir(exist_ok=True)
with mj.Renderer(m,height=480,width=640) as r:
    r.update_scene(d,camera='overview'); rgb=r.render().copy()
    r.enable_depth_rendering(); r.update_scene(d,camera='overview'); depth=r.render().copy()
plt.imsave(out/'camera_rgb.png',rgb); np.save(out/'camera_depth_m.npy',depth)
plt.imsave(out/'camera_depth_preview.png',depth,cmap='viridis')
print('Saved RGB, depth in metres (.npy) and colorized depth preview to',out)
