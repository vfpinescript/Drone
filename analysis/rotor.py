"""Differentiable hover rotor model (PyTorch): blade-element momentum + motor + noise.
Noise = compact loading tones (Gutin, plus decaying unsteady-loading harmonics after
Lowson & Ollerhead) + Brooks-Pope-Marcolini trailing-edge broadband, A-weighted."""
import torch,json,math,os
torch.set_default_dtype(torch.float64); torch.set_num_threads(1)
RHO,NU,A0=1.20,1.5e-5,341.; PI=math.pi
HERE=os.path.dirname(os.path.abspath(__file__))
class Polar(torch.nn.Module):
    def __init__(s):
        super().__init__()
        s.n=torch.nn.Sequential(torch.nn.Linear(4,40),torch.nn.Tanh(),torch.nn.Linear(40,40),torch.nn.Tanh(),torch.nn.Linear(40,2))
    @staticmethod
    def feat(m,t,Re,a): return torch.stack([(m-5)/2.5,(t-7)/2.5,(torch.log(Re)-11.)/.8,(a-4.5)/5.],-1)
    def forward(s,m,t,Re,a):          # -> cl, cd ; alpha in deg
        ac=torch.clamp(a,-4,13)
        o=s.n(Polar.feat(m,t,torch.clamp(Re,2e4,1.8e5),ac))
        ex=(a-ac).abs()
        return o[...,0]-0.03*ex, torch.exp(o[...,1])+0.02*ex
def train():
    d=torch.tensor(json.load(open(f"{HERE}/polars.json"))); d=d[(d[:,3]<=13)]
    torch.manual_seed(0); p=Polar(); i=torch.randperm(len(d)); nt=len(d)//10; te,tr=d[i[:nt]],d[i[nt:]]
    X=lambda q:(q[:,0],q[:,1],q[:,2],q[:,3])
    def loss(q):
        cl,cd=p(*X(q)); return ((cl-q[:,4])**2).mean()*4+((torch.log(cd)-torch.log(q[:,5]))**2).mean()
    o=torch.optim.Adam(p.parameters(),3e-3); sch=torch.optim.lr_scheduler.CosineAnnealingLR(o,5000)
    for k in range(5000): o.zero_grad();l=loss(tr);l.backward();o.step();sch.step()
    with torch.no_grad():
        cl,cd=p(*X(te)); print("surrogate held-out RMS: cl %.3f  cd %.1f%%"%(((cl-te[:,4])**2).mean()**.5,100*((cd/te[:,5]-1)**2).mean()**.5))
    torch.save(p.state_dict(),f"{HERE}/polar.pt")
def load():
    p=Polar(); p.load_state_dict(torch.load(f"{HERE}/polar.pt")); [q.requires_grad_(False) for q in p.parameters()]; return p
XS=torch.linspace(0.16,0.985,22); DX=XS[1]-XS[0]
def interp(ctrl,xc):                  # (...,K)->(...,34), linear, differentiable
    i=torch.clamp(torch.searchsorted(xc,XS)-1,0,len(xc)-2); w=(XS-xc[i])/(xc[i+1]-xc[i])
    return ctrl[...,i]*(1-w)+ctrl[...,i+1]*w
def bem(p,R,B,rpm,c,th,m,t):          # R,B,rpm: (N,) ; c[m],th[deg],m,t: (N,34)
    R_=R[:,None];B_=B[:,None];r=XS*R_;om=rpm[:,None]*PI/30;vi=0.06*om*R_
    def step(vi):
        W2=(om*r)**2+vi**2; phi=torch.atan2(vi,om*r); a=th-torch.rad2deg(phi)
        cl,cd=p(m,t,torch.sqrt(W2)*c/NU,a)
        s=torch.sin(phi)+1e-4
        ft=2/PI*torch.acos(torch.exp(-B_/2*(1-XS)/(XS*s))*.9999)
        fh=2/PI*torch.acos(torch.exp(-B_/2*(XS-.10)/(.10*s))*.9999)
        cn=cl*torch.cos(phi)-cd*torch.sin(phi)
        vi=.6*vi+.4*torch.sqrt(torch.clamp(B_*c*W2*cn/(8*PI*r*ft*fh),1e-4))
        return vi,W2,phi,a,cl,cd,cn
    with torch.no_grad():
        for k in range(40): vi=step(vi)[0]
    for k in range(9): vi,W2,phi,a,cl,cd,cn=step(vi)   # differentiate only the converged tail
    ct=cl*torch.sin(phi)+cd*torch.cos(phi); q=.5*RHO*W2*c*B_*DX*R_
    T=(q*cn).sum(-1);Q=(q*ct*r).sum(-1)
    return dict(T=T,Q=Q,P=Q*om[:,0],a=a,cl=cl,cd=cd,W=torch.sqrt(W2),vi=vi,dT=q*cn/(DX*R_))
def aw(f):
    f2=f*f; return 20*torch.log10(12194**2*f2*f2/((f2+20.6**2)*torch.sqrt((f2+107.7**2)*(f2+737.9**2))*(f2+12194**2)))+2
def J(n,x):
    n=abs(n);h=x/2;s=0
    for k in range(5): s=s+(-1)**k*h**(n+2*k)/float(math.factorial(k)*math.factorial(n+k))
    return s
def noise(o,R,B,rpm,c,dist=10.,th=math.radians(45),nrot=4,klaw=2.5):
    """dBA at `dist` m, 45 deg below the disc, 4 rotors summed incoherently."""
    om=rpm*PI/30;M=om*R/A0;tone=0.
    Re=.75*R
    for h in range(1,7):
        n=h*B; x=n*.8*M*math.sin(th); base=n*om/(2*math.sqrt(2)*PI*A0*dist); p2=0.
        for l in range(0,9):
            amp=1. if l==0 else .5*l**-klaw
            for sg in ([1] if l==0 else [1,-1]):
                Jm=torch.stack([J(int(nn)-sg*l,xx) for nn,xx in zip(n,x)])
                d=(n-sg*l)/n*A0/(om*Re**2)*o['Q']-o['T']*math.cos(th)
                p2=p2+(base*amp*d*Jm)**2
        tone=tone+p2/4e-10*10**(aw(n*om/(2*PI))/10)
    f=torch.logspace(2,4.2,18); fb=f*(2**(1/6)-2**(-1/6))
    W=o['W'][...,None];a=torch.clamp(o['a'],0,12.5)[...,None];C=c[...,None];Mm=W/A0;Rc=W*C/NU
    d0=.0601*Rc**-.114*C; dp=d0*10**(-.0432*a+.00113*a*a)
    ds=d0*torch.where(a<5,10**(.0679*a),.381*10**(.1516*a))
    S1=.02*Mm**-.6;S2=S1*torch.where(a<1.33,torch.ones_like(a),10**(.0054*(a-1.33)**2))
    def Af(st,pk):
        y=torch.sqrt(torch.log10(st/pk)**2+1e-9)
        return torch.where(y<.204,torch.sqrt(torch.clamp(67.552-886.788*y*y,1e-6))-8.219,torch.where(y<.244,-32.665*y+3.981,-142.795*y**3+103.656*y*y-57.757*y+6.006))
    def Bf(st,pk):
        y=torch.sqrt(torch.log10(st/pk)**2+1e-9)
        return torch.where(y<.13,torch.sqrt(torch.clamp(16.888-886.788*y*y,1e-6))-4.109,torch.where(y<.145,-83.607*y+8.138,-817.81*y**3+355.21*y*y-135.024*y+10.619))
    K1=-4.31*torch.log10(Rc)+156.3
    g=27.094*Mm+3.31;g0=23.43*Mm+4.651;be=72.65*Mm+10.74;b0=-34.19*Mm-13.82
    K2=K1+torch.where(a<g0-g,-60.,torch.where(a>g0+g,-12.,torch.sqrt(torch.clamp(be**2-(be/g)**2*(a-g0)**2,1e-3))+b0))
    G=lambda d:10*torch.log10(d*Mm**5*(DX*R)[:,None,None]*.5/dist**2)
    L=10**((G(dp)+Af(f*dp/W,S1)+K1-3)/10)+10**((G(ds)+Af(f*ds/W,S1)+K1-3)/10)+10**((G(ds)+Bf(f*ds/W,S2)+K2)/10)
    bb=(L.sum(1)*B[:,None]*10**(aw(f)/10)).sum(-1)
    return 10*torch.log10(nrot*(tone+bb)),10*torch.log10(nrot*tone),10*torch.log10(nrot*bb)
# ---- motor: T-Motor/LIGPOWER MN4004 published constants
MOT={300:dict(R=.452,I0=.2,m=53,Imax=9.),400:dict(R=.359,I0=.2,m=53,Imax=12.)}
def motor(kv,rpm,Q):
    M_=MOT[kv];I=Q*kv*2*PI/60+M_['I0'];V=rpm/kv+I*M_['R'];return V*I,V,I
def stock(D,pitch):                   # estimated outline of a thin carbon prop of this class
    R=D*.0254/2; xc=torch.tensor([.16,.3,.45,.6,.8,.93,1.]);c=interp(torch.tensor([.11,.155,.15,.128,.092,.068,.04])*R,xc)
    return R,c,torch.rad2deg(torch.atan(pitch*.0254/(2*PI*XS*R)))+2.0
if __name__=="__main__":
    train(); p=load()
    data=[(13,4.4,[(3173,.06,311),(4394,.11,608),(5317,.16,895)]),(14,4.8,[(3045,.08,374),(4208,.14,753),(5092,.20,1107)]),
          (15,5,[(2860,.09,474),(3966,.17,918),(4711,.24,1311)]),(16,5.4,[(2689,.11,534),(3640,.20,1028),(4210,.27,1295)])]
    print("prop  rpm   T_meas T_model err%  Q_meas Q_model | Pelec model")
    e=[]
    for D,pt,rows in data:
        for rpm,Q,T in rows:
            R,c,th=stock(D,pt);N=torch.ones(1)
            o=bem(p,N*R,N*2,N*rpm,c[None],th[None],torch.full((1,22),5.),torch.full((1,22),6.))
            t=o['T'].item()/9.81*1e3;e.append((t/T-1,o['Q'].item()/Q-1))
            print(f"{D}x{pt} {rpm} {T:6d} {t:6.0f} {100*(t/T-1):+5.1f}  {Q:.3f} {o['Q'].item():.3f} | {motor(300,rpm,Q)[0]:.0f} W at measured Q")
    e=torch.tensor(e);print("mean thrust err %.1f%%, rms %.1f%%; mean torque err %.1f%%, rms %.1f%%"%(100*e[:,0].mean(),100*(e[:,0]**2).mean()**.5,100*e[:,1].mean(),100*(e[:,1]**2).mean()**.5))
