import itertools, sys, time
import arm_b as A
t=time.time(); P=A.parts()
for k,s in P.items():
    bb=s.BoundingBox()
    print(f"{k:13s} valid={s.isValid()} solids={len(s.Solids())} vol={s.Volume():8.0f} x[{bb.xmin:6.1f},{bb.xmax:6.1f}] y[{bb.ymin:6.1f},{bb.ymax:6.1f}] z[{bb.zmin:6.1f},{bb.zmax:6.1f}]")
print(f"{time.time()-t:.1f}s")
POSES={"home":[0,0,0,0,0,0],"frente":[0,60,60,40,0,10],"tras":[0,-60,-70,-60,90,15],
       "esticado":[45,90,0,0,0,0],"dobrado":[0,30,90,90,-90,5],"punho_neg":[0,0,-90,-90,45,15],
       "ombro_neg":[0,-90,0,0,0,0],"cot90":[0,0,90,0,30,0]}
SKIP={frozenset(("pinion","jaw_A")),frozenset(("pinion","jaw_B")),frozenset(("painel","cabinet_tray"))}
def bov(a,b):
    A_,B_=a.BoundingBox(),b.BoundingBox()
    return not(A_.xmax<B_.xmin or B_.xmax<A_.xmin or A_.ymax<B_.ymin or B_.ymax<A_.ymin or A_.zmax<B_.zmin or B_.zmax<A_.zmin)
tot=0
for pn in (sys.argv[1:] or POSES):
    objs=A.assemble(POSES[pn],with_horns=False); hits=[]
    for (na,a,_),(nb,b,_) in itertools.combinations(objs,2):
        if frozenset((na,nb)) in SKIP or not bov(a,b): continue
        v=a.intersect(b).Volume()
        if v>0.5: hits.append((na,nb,v))
    tot+=len(hits); print(f"[{pn}]", "OK" if not hits else "")
    for h in hits: print(f"   COLISÃO {h[0]} x {h[1]}: {h[2]:.1f} mm3")
for op in (0,5,10,15):
    o=dict((n,s) for n,s,_ in A.assemble([0,0,0,0,0,op],False))
    print(f"garra {op} mm: pinhão∩A {o['pinion'].intersect(o['jaw_A']).Volume():.2f}  pinhão∩B {o['pinion'].intersect(o['jaw_B']).Volume():.2f}  A∩B {o['jaw_A'].intersect(o['jaw_B']).Volume():.2f}  A∩guia {o['jaw_A'].intersect(o['gripper_cap']).Volume():.2f} B∩guia {o['jaw_B'].intersect(o['gripper_cap']).Volume():.2f}")
print("TOTAL",tot)
