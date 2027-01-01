"""Turn the BESO element states into a printable, 4-fold symmetric skin.
Outputs skin_mask.npy (for re-analysis) and skin_polys.json (smoothed outline for FreeCAD)."""
import numpy as np,csv,json,sys,glob
from scipy import ndimage as nd
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
H,R=2.5,85.;n=68
f=sys.argv[1]; keep=float(sys.argv[2]) if len(sys.argv)>2 else .5
A=np.zeros((n,n));S=np.zeros((n,n))
for r in list(csv.reader(open(f)))[1:]:
    x,y=float(r[1]),float(r[2]); i,j=int((x+R)//H),int((y+R)//H); A[i,j]+=float(r[4]); S[i,j]+=float(r[5])
sym=lambda M:sum(np.rot90(m,k) for m in(M,M.T) for k in range(4))/16
A=sym(A)
m=nd.gaussian_filter(A,.7)>keep*.9
c=(np.arange(n)+.5)*H-R;X,Y=np.meshgrid(c,c,indexing="ij")
a=np.maximum(abs(X),abs(Y));b=np.minimum(abs(X),abs(Y));disc=np.hypot(X,Y)<R
fixed=((b<11.3)&((a>67)&(a<82)|(a>27)&(a<40))|(np.hypot(abs(X)-35,abs(Y)-35)<5.2))&disc
m=(m|fixed)&disc
m=nd.binary_opening(nd.binary_closing(m),np.ones((2,2)))|fixed           # no struts thinner than ~5 mm
m=(sym(m.astype(float))>.49)|fixed
l,k=nd.label(m); m=l==np.argmax(np.bincount(l[l>0]))
h,_=nd.label(~m); [m.__setitem__(h==q,True) for q in range(1,h.max()+1) if (h==q).sum()<5]   # fill pin-holes
np.save("skin_mask.npy",m)
up=np.kron(np.pad(m,2).astype(float),np.ones((8,8)));up=nd.gaussian_filter(up,7)
ax=(np.arange(up.shape[0])+.5)*H/8-R-2*H
cs=plt.contour(ax,ax,up.T,levels=[.5]);P=[]
for p in cs.get_paths():
    for q in p.to_polygons():
        q=q[:-1]; L=np.r_[0,np.cumsum(np.hypot(*np.diff(np.r_[q,q[:1]],axis=0).T))]
        N=max(12,int(L[-1]/2.0));t=np.linspace(0,L[-1],N,endpoint=False);qq=np.r_[q,q[:1]]
        q=np.c_[np.interp(t,L,qq[:,0]),np.interp(t,L,qq[:,1])];ar=.5*np.sum(q[:,0]*np.roll(q[:,1],-1)-q[:,1]*np.roll(q[:,0],-1))
        if abs(ar)>20:P.append((abs(ar),q.round(3).tolist()))
P.sort(key=lambda z:-z[0]);json.dump([p for _,p in P],open("skin_polys.json","w"))
net=P[0][0]-sum(p[0] for p in P[1:]);print("loops",len(P),"skin area mm2 %.0f, mass per 0.8 mm skin %.1f g, two %.1f g"%(net,net*.8*2.67e-3,2*net*.8*2.67e-3))
plt.figure(figsize=(5,5));[plt.fill(*np.array(p).T,color="#336" if i==0 else "w") for i,(_,p) in enumerate(P)];plt.axis("equal");plt.savefig("skin.png",dpi=70)
