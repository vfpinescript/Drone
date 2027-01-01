"""Stress/stiffness check of the real hub CAD (both halves + tubes, bonded) with CalculiX C3D10."""
import gmsh,numpy as np,subprocess,sys,re
SZ=float(sys.argv[1]);J=sys.argv[2];tubeE=float(sys.argv[3]) if len(sys.argv)>3 else 100000.;ri=float(sys.argv[4]) if len(sys.argv)>4 else 5.
gmsh.initialize();gmsh.option.setNumber("General.Terminal",0);o=gmsh.model.occ
a=o.importShapes("../cad/parts/hub_half.step");b=o.copy(a);o.rotate(b,0,0,0,1,0,0,np.pi)
T=[]
for k in range(4):
    c,s=np.cos(np.pi/2*k),np.sin(np.pi/2*k);L=90.
    t=o.cut([(3,o.addCylinder(27.5*c,27.5*s,0,L*c,L*s,0,6.075))],[(3,o.addCylinder(27.5*c,27.5*s,0,L*c,L*s,0,ri))])[0];T+=t
_,mp=o.fragment(a+b,T);o.synchronize()
hub=sorted({t for m in mp[:2] for d,t in m});tub=sorted({t for m in mp[2:] for d,t in m}-set(hub));
gmsh.option.setNumber("Mesh.MeshSizeMax",SZ);gmsh.option.setNumber("Mesh.MeshSizeMin",.8);gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",8);gmsh.option.setNumber("Mesh.ElementOrder",2);gmsh.option.setNumber("Mesh.SecondOrderLinear",1);gmsh.option.setNumber("General.NumThreads",2);gmsh.option.setNumber("Mesh.Algorithm3D",10)
gmsh.model.mesh.generate(3)
nt,xy,_=gmsh.model.mesh.getNodes();P=dict(zip(nt.astype(int),xy.reshape(-1,3)))
def els(v):
    r=[]
    for t in v:
        ty,et,en=gmsh.model.mesh.getElements(3,t)
        for y,e,n in zip(ty,et,en):
            if y==11:r+=[(int(i),[int(q) for q in c]) for i,c in zip(e,n.reshape(-1,10))]
    return r
H,U=els(hub),els(tub);used={n for _,c in H+U for n in c};ids=np.array(sorted(used));X=np.array([P[i] for i in ids]);hn=np.array(sorted({n for _,c in H for n in c}))
HX=np.array([P[i] for i in hn]);fix=hn[(np.abs(np.hypot(np.abs(HX[:,0])-35,np.abs(HX[:,1])-35)-1.65)<.05)&(HX[:,2]<0)]
ends=[];RM=302.;
for ax,sg in((0,1),(1,1),(0,-1),(1,-1)):
    m=X[:,ax]*sg>117.5-1e-3;ends.append((ax,sg,ids[m],X[m]))
def load(e,Fz,Ft):
    ax,sg,i,x=e;z=x[:,2];t=x[:,1-ax];l=RM-117.5;out=[];fr=-Fz*l*z/(z@z)-Ft*l*t/(t@t)
    for n,f in zip(i,fr):out+=[(n,ax+1,f*sg),(n,3,Fz/len(i))]+([(n,2-ax,Ft/len(i))] if Ft else [])
    return out
F,S=13.3,8.
# Inertia relief for unbalanced cases: each arm tip carries ~0.10 kg at 0.302 m, the centre adds little
# roll inertia, so most of a roll torque is reacted at the arm tips and never crosses the hub.
mt,rt,Ic,M=.100,.302,.0030,1.47
def relieved(f):                       # f = thrust on arms +x,+y,-x,-y -> net shear entering the hub per arm
    I=2*mt*rt*rt+Ic;ax=(f[0]-f[2])*rt/I;ay=(f[1]-f[3])*rt/I;az=sum(f)/M
    return [f[0]-mt*(az+ax*rt),f[1]-mt*(az+ay*rt),f[2]-mt*(az-ax*rt),f[3]-mt*(az-ay*rt)]
def arms(f):return sum((load(e,q,0) for e,q in zip(ends,f)),[])
roll=relieved([F,F,0,0]);leg=relieved([30,0,0,0]);print("net arm loads  roll:",np.round(roll,1)," one-leg landing:",np.round(leg,1))
steps=[arms([F]*4),arms(roll),arms(leg),sum((load(e,0,S*e[1]*(1 if e[0]==0 else -1)) for e in ends),[])]
with open(J+".inp","w") as f:
    f.write("*NODE,NSET=NALL\n");[f.write(f"{i},{p[0]:.6g},{p[1]:.6g},{p[2]:.6g}\n") for i,p in zip(ids,X)]
    for nm,L in(("HUB",H),("TUBE",U)):
        f.write(f"*ELEMENT,TYPE=C3D10,ELSET={nm}\n");[f.write(f"{e},"+",".join(map(str,c[:8]+[c[9],c[8]]))+"\n") for e,c in L]
    f.write("*NSET,NSET=FIX\n"+",\n".join(map(str,fix))+"\n")
    for nm,E,nu,r in(("HUB",70000,.33,2.67e-9),("TUBE",tubeE,.3,1.55e-9)):f.write(f"*MATERIAL,NAME=M{nm}\n*ELASTIC\n{E},{nu}\n*DENSITY\n{r}\n*SOLID SECTION,ELSET={nm},MATERIAL=M{nm}\n")
    f.write("*BOUNDARY\nFIX,1,3\n")
    for L in steps:
        f.write("*STEP\n*STATIC\n*CLOAD,OP=NEW\n");[f.write(f"{n},{d},{v:.6g}\n") for n,d,v in L];f.write("*EL PRINT,ELSET=HUB\nS\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n")
print(J,"nodes",len(ids),"hub els",len(H),"fixed nodes",len(fix),flush=True)
r=subprocess.run(["ccx","-i",J],capture_output=True,text=True)
if "*ERROR" in r.stdout:print(r.stdout[-800:])
C={e:np.mean([P[n] for n in c[:4]],0) for e,c in H};st=-1;mode=None;res=[{} for _ in steps];u=[0]*len(steps)
for l in open(J+".dat"):
    if "stresses" in l:st+=1;mode="s";continue
    if "displacements" in l:mode="u";continue
    q=l.split()
    if mode=="s" and len(q)==8:
        a=list(map(float,q[2:]));v=(.5*((a[0]-a[1])**2+(a[1]-a[2])**2+(a[2]-a[0])**2)+3*(a[3]**2+a[4]**2+a[5]**2))**.5;e=int(q[0]);res[st][e]=max(res[st].get(e,0),v)
    elif mode=="u" and len(q)==4:u[st]=max(u[st],np.linalg.norm(list(map(float,q[1:]))))
for n,R,d in zip(("all four arms, limit thrust","full roll command (relieved)","30 N one-leg landing","torsion / prop strike"),res,u):
    e=np.array(list(R));v=np.array([R[i] for i in e]);c=np.array([C[i] for i in e]);far=np.hypot(abs(c[:,0])-35,abs(c[:,1])-35)>5.5;k=np.argmax(np.where(far,v,0))
    print("  %-30s max %.0f MPa at bolts, %.0f MPa elsewhere @(%.0f,%.0f,%.1f), 99.9%%=%.0f, disp at r=117 %.2f mm"%(n,v.max(),v[k],*c[k],np.percentile(v[far],99.9),d))
