"""How robust is 'quieter than a stock prop'? Same thrust, many noise-model assumptions, 4 rotors at 10 m."""
import json,math,itertools,sys,torch
import rotor
from rotor import *
r=json.load(open("chosen_rotor.json"));p=load();N=torch.ones(1)
T=json.load(open("performance.json"))["500"]["auw"]/4e3*9.81
geo={"ours 16in 3-blade":(3*N,torch.tensor([r["D"]*.0127]),*[torch.tensor(r[k])[None]*(1e-3 if k=="c" else 1) for k in("c","th","m","t")])}
for nm,D,pt in(("stock 15x5",15,5),("stock 16x5.4",16,5.4)):
    R,c,th=stock(D,pt);f=torch.ones(1,len(XS));geo[nm]=(2*N,R*N,c[None],th[None],5*f,6*f)
S={}
for nm,(B,R,c,th,m,t) in geo.items():
    n=torch.tensor([2200.])
    for _ in range(12):o=bem(p,R,B,n,c,th,m,t);n=n*torch.sqrt(T/o["T"])
    S[nm]=(o,R,B,n,c)
res={k:[] for k in S}
for klaw,ang,bb,tone in itertools.product((1.5,2.,2.5,3.),(15,45,75),(-5,0,5),(0,10)):
    for nm,(o,R,B,n,c) in S.items():
        _,to,br=noise(o,R,B,n,c,th=math.radians(ang),klaw=klaw)
        res[nm].append(10*math.log10(10**((to.item()+tone)/10)+10**((br.item()+bb)/10)))
a=res["ours 16in 3-blade"]
for nm in S:
    print("%-18s %4.0f rpm  %.0f..%.0f dBA"%(nm,S[nm][3].item(),min(res[nm]),max(res[nm])),end="")
    if nm!="ours 16in 3-blade":
        d=sorted(y-x for x,y in zip(a,res[nm]));print("  advantage of ours: worst %.1f, median %.1f, best %.1f dB; quieter in %d of %d"%(d[0],d[len(d)//2],d[-1],sum(q>0 for q in d),len(d)),end="")
    print()
