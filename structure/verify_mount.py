"""Motor mount: bore held by the tube, limit thrust + motor torque + side load on the four slots."""
import gmsh,numpy as np,subprocess
gmsh.initialize();gmsh.option.setNumber("General.Terminal",0);gmsh.model.occ.importShapes("../cad/parts/motor_mount.step");gmsh.model.occ.synchronize()
for k,v in(("MeshSizeMax",1.6),("MeshSizeMin",.4),("MeshSizeFromCurvature",12),("ElementOrder",2),("SecondOrderLinear",1)):gmsh.option.setNumber("Mesh."+k,v)
gmsh.model.mesh.generate(3);nt,xy,_=gmsh.model.mesh.getNodes();P=dict(zip(nt.astype(int),xy.reshape(-1,3)));E=[]
for ty,et,en in zip(*gmsh.model.mesh.getElements(3)):
    if ty==11:E+=[(int(i),[int(q) for q in c]) for i,c in zip(et,en.reshape(-1,10))]
ids=np.array(sorted({n for _,c in E for n in c}));X=np.array([P[i] for i in ids]);r=np.hypot(X[:,1],X[:,2])
fix=ids[(abs(r-6.075)<.02)&(abs(X[:,0])<15.1)&(X[:,2]>-5)];rh=np.hypot(X[:,0],X[:,1]);an=np.degrees(np.arctan2(X[:,1],X[:,0]))%90
m=(abs(X[:,2]-9)<1e-3)&(rh>7)&(rh<13.5)&(abs(an-45)<16);L=ids[m];XL=X[m];n=len(L);R2=(XL[:,0]**2+XL[:,1]**2).sum()
with open("mm.inp","w") as f:
    f.write("*NODE,NSET=NALL\n");[f.write(f"{i},{p[0]:.6g},{p[1]:.6g},{p[2]:.6g}\n") for i,p in zip(ids,X)]
    f.write("*ELEMENT,TYPE=C3D10,ELSET=M\n");[f.write(f"{e},"+",".join(map(str,c[:8]+[c[9],c[8]]))+"\n") for e,c in E]
    f.write("*NSET,NSET=FIX\n"+",\n".join(map(str,fix))+"\n*MATERIAL,NAME=A\n*ELASTIC\n70000,.33\n*SOLID SECTION,ELSET=M,MATERIAL=A\n*BOUNDARY\nFIX,1,3\n*STEP\n*STATIC\n*CLOAD\n")
    for i,p in zip(L,XL):f.write(f"{i},3,{13.3/n:.6g}\n{i},1,{-270*p[1]/R2+5/n:.6g}\n{i},2,{270*p[0]/R2+5/n:.6g}\n")
    f.write("*EL PRINT,ELSET=M\nS\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n")
subprocess.run(["ccx","-i","mm"],capture_output=True);s={};u=0;md=""
for l in open("mm.dat"):
    md="s" if "stresses" in l else "u" if "displacements" in l else md;q=l.split()
    if md=="s" and len(q)==8:
        a=list(map(float,q[2:]));v=(.5*((a[0]-a[1])**2+(a[1]-a[2])**2+(a[2]-a[0])**2)+3*(a[3]**2+a[4]**2+a[5]**2))**.5;s[q[0]]=max(s.get(q[0],0),v)
    elif md=="u" and len(q)==4:u=max(u,np.linalg.norm(list(map(float,q[1:]))))
v=np.array(list(s.values()));print("motor mount: nodes",len(ids),"fixed",len(fix),"loaded",n,"max %.0f MPa, 99.9%% %.0f, disp %.3f mm"%(v.max(),np.percentile(v,99.9),u))
