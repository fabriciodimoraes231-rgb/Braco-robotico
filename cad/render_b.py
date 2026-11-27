import sys, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import arm_b as A
COL={"orange":[0.95,0.55,0.0],"graphite":[0.2,0.21,0.23],"steel":[0.62,0.64,0.67],"servo":[0.18,0.36,0.85],"horn":[0.95,0.95,0.95],"pcb_dark":[0.1,0.1,0.12],"pcb_blue":[0.12,0.34,0.79]}
def render(q,path,elev=18,azim=-60,lim=(-110,150,-130,130,0,260)):
    fig=plt.figure(figsize=(9,9),dpi=100); ax=fig.add_subplot(111,projection="3d")
    L=np.array([0.3,-0.7,0.65]); L/=np.linalg.norm(L)
    for n,s,c in A.assemble(q):
        v,t=s.tessellate(0.3,0.4); V=np.array([[p.x,p.y,p.z] for p in v]); F=V[np.array(t)]
        nr=np.cross(F[:,1]-F[:,0],F[:,2]-F[:,0]); nr/=(np.linalg.norm(nr,axis=1)[:,None]+1e-9)
        sh=0.4+0.6*np.clip(nr@L,0,1)
        ax.add_collection3d(Poly3DCollection(F,facecolors=np.array(COL[c])[None,:]*sh[:,None],linewidths=0))
    ax.set_xlim(*lim[:2]);ax.set_ylim(*lim[2:4]);ax.set_zlim(*lim[4:]);ax.set_box_aspect((1,1,1))
    ax.view_init(elev,azim);ax.set_axis_off();plt.tight_layout();plt.savefig(path);plt.close()
if __name__=="__main__": render([0,35,55,40,0,8],"/tmp/b_pose.png")
if __name__=="__main__": render([0,35,55,40,0,8],"/tmp/b_grip.png",elev=25,azim=-20,lim=(60,200,-70,70,60,200))
