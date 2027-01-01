"""Structured hex model of the two-half printed AlSi10Mg hub (0.8 mm skins) with four tubes. mm, N, MPa, tonne.
usage: hub_model.py out.inp [mask.npy]   (mask = plate cells kept, 4-fold symmetric)"""
import numpy as np,sys
H=2.5;R=85.;n=int(2*R/H);tp=0.8
zs=[-6.8,-6,-5,0,5,6,6.8]                       # plate, clamp, tube, tube, clamp, plate
LIMIT=dict(thrust=13.3,side=8.0,rm=302.)    # 1.5 x max thrust per motor; side load; motor radius
def build(path,mask=None):
    xc=(np.arange(n)+.5)*H-R; X,Y=np.meshgrid(xc,xc,indexing="ij"); rad=np.hypot(X,Y)
    disc=rad<R
    tube=((abs(Y)<6.3)&(abs(X)>20)|(abs(X)<6.3)&(abs(Y)>20))&disc
    a=np.where(abs(X)>abs(Y),abs(X),abs(Y)); b=np.where(abs(X)>abs(Y),abs(Y),abs(X))
    clamp=(b<11.3)&((a>67)&(a<82)|(a>27)&(a<40))&disc
    bat=(abs(abs(X)-35)<3.2)&(abs(abs(Y)-35)<3.2)      # battery / payload rail bolts
    fixed=clamp|bat
    plate=disc if mask is None else (disc&(mask|fixed))
    lay=[plate,clamp,tube,tube,clamp,plate]
    nid={};nodes=[];els={"DESIGN":[],"PAD":[],"CLAMP":[],"TUBE":[]};cells={}
    def N(i,j,k):
        if (i,j,k) not in nid: nid[(i,j,k)]=len(nodes)+1;nodes.append((i*H-R,j*H-R,zs[k]))
        return nid[(i,j,k)]
    e=0
    for k,L in enumerate(lay):
        for i,j in zip(*np.where(L)):
            e+=1;c=[N(i,j,k),N(i+1,j,k),N(i+1,j+1,k),N(i,j+1,k),N(i,j,k+1),N(i+1,j,k+1),N(i+1,j+1,k+1),N(i,j+1,k+1)]
            s="TUBE" if k in(2,3) else "CLAMP" if k in(1,4) else ("PAD" if fixed[i,j] else "DESIGN")
            els[s].append((e,c));cells[e]=(i,j,k)
    P=np.array(nodes)
    fix=[q for q,(i,j,k) in ((v,kk) for kk,v in nid.items()) if k==0 and any(bat[min(max(i+a,0),n-1),min(max(j+b,0),n-1)] for a in(-1,0) for b in(-1,0))]
    # arm end loads at the outermost tube face: shear + bending couple
    ends=[]
    for ax,sg in((0,1),(0,-1),(1,1),(1,-1)):
        rr=P[:,ax]*sg;m=(abs(P[:,1-ax])<7.6)&(abs(P[:,2])<5.1);rmax=rr[m].max();ids=np.where(m&(rr>rmax-.1))[0];ends.append((ax,sg,rmax,ids))
    def load(arm,Fz,Ft):
        ax,sg,r0,ids=arm;out=[];arm_l=LIMIT["rm"]-r0;zz=P[ids,2];tt=P[ids,1-ax]
        fr=-Fz*arm_l*zz/(zz**2).sum() - (Ft*arm_l*tt/(tt**2).sum())     # radial forces giving both couples
        for q,f in zip(ids,fr):
            out.append((q+1,ax+1,f*sg));out.append((q+1,3,Fz/len(ids)))
            if Ft: out.append((q+1,2-ax,Ft/len(ids)))
        return out
    F,S=LIMIT["thrust"],LIMIT["side"]
    steps=[sum((load(a,F,0) for a in ends),[]),                                    # full pull-up
           sum((load(a,F if a[0]==0 else 0,0) for a in ends),[]),                  # diagonal pair only
           load(ends[0],F,0)+load(ends[3],F,0),                                    # roll
           sum((load(a,0,S*a[1]*(1 if a[0]==0 else -1)) for a in ends),[])]        # torsion / prop strike
    with open(path,"w") as f:
        f.write("*NODE, NSET=NALL\n");[f.write(f"{i+1},{p[0]},{p[1]},{p[2]}\n") for i,p in enumerate(nodes)]
        for s,L in els.items():
            if L: f.write(f"*ELEMENT, TYPE=C3D8I, ELSET={s}\n");[f.write(f"{e},"+",".join(map(str,c))+"\n") for e,c in L]
        f.write("*NSET, NSET=FIX\n"+",\n".join(map(str,fix))+"\n")
        for s,E,nu,rho in(("DESIGN",70000,.33,2.67e-9),("PAD",70000,.33,2.67e-9),("CLAMP",35000,.33,1.3e-9),("TUBE",51000,.3,.6e-9)):
            if els[s]: f.write(f"*MATERIAL, NAME=M{s}\n*ELASTIC\n{E},{nu}\n*DENSITY\n{rho}\n*SOLID SECTION, ELSET={s}, MATERIAL=M{s}\n")
        f.write("*BOUNDARY\nFIX,1,3\n")
        for L in steps:
            f.write("*STEP\n*STATIC\n*CLOAD, OP=NEW\n");[f.write(f"{q},{d},{v:.6g}\n") for q,d,v in L]
            f.write("*NODE FILE\nU\n*EL FILE\nS\n*NODE PRINT, NSET=NALL\nU\n*END STEP\n")
    area=plate.sum()*H*H
    return dict(cells=cells,plate_mass_g=2*area*tp*2.67e-3,design=len(els["DESIGN"]),nodes=len(nodes),ends=ends,P=P)
if __name__=="__main__":
    m=np.load(sys.argv[2]) if len(sys.argv)>2 else None
    i=build(sys.argv[1],m);print("nodes",i["nodes"],"design els",i["design"],"plate mass g %.1f"%i["plate_mass_g"])
