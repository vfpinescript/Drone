"""Interference check on every pair of parts (triangle-mesh booleans), plus the swept rotor discs."""
import pickle,sys,math,numpy as np,manifold3d as m3
K=pickle.load(open(sys.argv[1],"rb"));bad=0
def man(v,f):
    global bad
    u,i=np.unique(np.round(v,3),axis=0,return_inverse=True);f=i.reshape(-1)[f.astype(int)].astype(np.uint32);f=f[(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,0]!=f[:,2])]
    q=m3.Manifold(m3.Mesh(u.astype(np.float32),f))
    if q.is_empty():bad+=1
    return q
C=[(n,g,[(x,x.bounding_box()) for x in (man(v,f) for v,f in L) if not x.is_empty()]) for n,g,L in K]
hit=lambda a,b:all(a[i]<b[i+3] and b[i]<a[i+3] for i in range(3))
for i in range(len(C)):
    for j in range(i+1,len(C)):
        v=sum(abs((x^y).volume()) for x,a in C[i][2] for y,b in C[j][2] if hit(a,b))
        if v>1.5:print("CLASH %-38s %-38s %.1f mm3"%(C[i][0],C[j][0],v))
R=16*25.4/2+1;rm=16*25.4*1.05/math.sqrt(2)/math.sqrt(2)
for sx in(1,-1):
    for sy in(1,-1):
        d=m3.Manifold.cylinder(14,R,R,96).translate((sx*rm,sy*rm,22));b=d.bounding_box()
        for n,g,L in C:
            if g not in("rotors","propulsion") and any(hit(b,y) and abs((d^x).volume())>1 for x,y in L):print("ROTOR SWEEP HIT",n)
print("checked",len(C),"components;",bad,"solids could not be meshed cleanly and were skipped")
