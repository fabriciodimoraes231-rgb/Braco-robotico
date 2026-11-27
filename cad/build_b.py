"""Exporta o conceito B: STL/STEP, malhas do visualizador e torque estimado."""
import json, os, base64
import numpy as np, cadquery as cq
import arm_b as A
from arm import M, apply
from params import *
ROOT=os.path.dirname(os.path.abspath(__file__)); OUT=os.path.join(ROOT,"..","export")
for d in ("stl","step"): os.makedirs(os.path.join(OUT,d),exist_ok=True)
P=A.parts()
PRINT={"base":(1,"grafite"),"turntable":(1,"laranja"),"link2_A":(1,"laranja"),"link2_B":(1,"laranja"),
       "link3_A":(1,"laranja"),"link3_B":(1,"laranja"),"wrist_A":(1,"laranja"),"wrist_B":(1,"laranja"),
       "gripper_body":(1,"grafite"),"gripper_cap":(1,"grafite"),"pinion":(1,"cinza"),"jaw_A":(1,"cinza"),
       "jaw_B":(1,"cinza"),"cap":(8,"grafite"),
       "cabinet_tray":(1,"grafite"),"cabinet_lid":(1,"laranja"),"canaleta":(2,"grafite"),"canaleta_punho":(1,"grafite")}
for n in PRINT:
    cq.exporters.export(P[n],os.path.join(OUT,"stl",f"{n}.stl"),tolerance=0.02,angularTolerance=0.1)
    cq.exporters.export(P[n],os.path.join(OUT,"step",f"{n}.step"))
asm=cq.Assembly(name="braco_industrial")
CC={"pcb_dark":cq.Color(0.1,0.1,0.12),"pcb_blue":cq.Color(0.1,0.3,0.7),"orange":cq.Color(0.95,0.55,0.0),"graphite":cq.Color(0.2,0.21,0.23),"steel":cq.Color(0.62,0.64,0.67),"servo":cq.Color(0.18,0.36,0.85),"horn":cq.Color(0.95,0.95,0.95)}
for n,s,c in A.assemble([0,35,55,40,0,8]): asm.add(s,name=n,color=CC[c])
asm.save(os.path.join(OUT,"step","montagem_completa.step"))

# malhas web
blob=bytearray(); man=[]
for n,part,parent,mat,color in A.objects():
    s=apply(P[part],mat); v,t=s.tessellate(0.06,0.2)
    V=np.array([[p.x,p.y,p.z] for p in v],dtype=np.float32); Tt=np.array(t,dtype=np.uint32)
    ov=len(blob); blob+=V.tobytes(); ot=len(blob); blob+=Tt.tobytes()
    man.append(dict(name=n,parent=parent,kind=color,v=[ov,len(V)],t=[ot,len(Tt)]))

# torque
RHO=1.24e-3*0.7; MS,MHW=9.0,1.5
def torque(q,joint):
    F=A.frames(q); ax=F[joint][:3,3]; order=["L2","L3","L4"]
    after=set(order[order.index(joint):])|{"G","jA","jB","pin"}
    tot=0
    for n,part,parent,mat,color in A.objects():
        if parent not in after or color=="horn": continue
        s=apply(P[part],M(F[parent],mat)); m=MS+MHW if color=="servo" else pmass(s)
        tot+=m*abs(s.Center().x-ax[0])/10
    return round(tot/1000,2)
def pmass(sh, t=1.2, inf=0.15, rho=1.24e-3):
    V=sh.Volume(); A_=min(sh.Area()*t,V); return rho*(A_+inf*(V-A_))
mass={n:round(pmass(P[n])*PRINT[n][0],1) for n in PRINT}
EXTRA={"esp32":9.6,"pca9685":9.0,"xl4015":16.0,"painel":12.0}
def stability(q, axis):
    F=A.frames(q); tot=0; mom=0
    for n,part,parent,mat,color in A.objects():
        if color=="horn": continue
        s_=apply(P[part],M(F[parent],mat))
        m=MS if color=="servo" else EXTRA.get(part, pmass(s_))
        c=s_.Center(); v=c.x if axis=="x" else c.y
        tot+=m; mom+=m*v
    tot+=20; # cabos e parafusos ~20 g no centro
    xc=mom/tot; edge=A.CAB_X if axis=="x" else A.CAB_Y
    tip=(F["G"]@np.array([A.JAW_X1-8,0,0,1]))[:3]; xt=tip[0] if axis=="x" else tip[1]
    return dict(massa_total_g=round(tot), centro_mm=round(xc,1), carga_max_na_garra_g=round(tot*(edge-xc)/(xt-edge)))
tq={"ombro_horizontal":torque([0,90,0,0,0,0],"L2"),"ombro_45":torque([0,45,0,0,0,0],"L2"),
    "cotovelo_horizontal":torque([0,0,90,0,0,0],"L3")}
F0=A.frames([0,90,0,0,0,0]); tip=(F0["G"]@np.array([A.JAW_X1-8,0,0,1]))[:3]; j2=F0["L2"][:3,3]
est=dict(massas_g=mass,torque_kgcm=tq,tombamento_frente=stability([0,90,0,0,0,0],"x"),tombamento_lado=stability([90,90,0,0,0,0],"y"),alcance_mm=round(float(np.hypot(tip[0],tip[1])),0),
         ombro_ate_ponta_mm=round(float(tip[0]-j2[0]),0))
print(json.dumps(est,indent=1,ensure_ascii=False))
json.dump(est,open(os.path.join(OUT,"estimativas.json"),"w"),indent=1,ensure_ascii=False)
consts=dict(SX=SHOULDER_X,ZJ2=A.Z_J2,L2=L2,L3=L3,PX0=A.P_X0,RP=A.P_RP,G0=A.G0,GMAX=A.G_MAX,JAWX1=A.JAW_X1)
web=os.path.join(ROOT,"..","web"); os.makedirs(web,exist_ok=True)
open(os.path.join(web,"meshes.js"),"w").write("window.ARM="+json.dumps(dict(consts=consts,objects=man,est=est,parts={k:list(v) for k,v in PRINT.items()},b64=base64.b64encode(bytes(blob)).decode()))+";")
print("web MB",len(blob)/1e6, "tris",sum(m['t'][1] for m in man))
