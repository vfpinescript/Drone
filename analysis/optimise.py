"""Joint blade/RPM optimisation for many (diameter, blade count, noise weight) cases at once."""
import torch,json,sys,math
from rotor import *
QCAL=1.12   # torque calibration from the validation table
M_FIXED=dict(motors=212,flight_controller=10,esc_4in1=14,power_board=12,video_computer=9,flight_camera=4,
  media_converter=20,fibre_500m=24,spool_and_nozzle=22,flow_range_sensor=3,backup_receiver=2,wiring=28,
  hub=45,arm_clamps=12,motor_mounts=16,legs=16,payload_rail=8,fasteners=12)
BAT={"4S1P 21700 P50B":(4*71+16,72.,14.4,4*.0128),"6S1P 21700 P50B":(6*71+20,108.,21.6,6*.0128)}
PAY=500
K=torch.tensor([.16,.3,.45,.6,.75,.88,.985])
def arm_len(D): return (D*25.4*1.05/math.sqrt(2)-45)          # mm, tube outside the hub
def unpack(v,R):
    c=interp(.05+.17*torch.sigmoid(v['c']),K)*R[:,None]; th=interp(v['t'],K)
    m=interp(2.5+4.5*torch.sigmoid(v['m']),K); t=interp(torch.tensor([10.,8.5,7,6,5.5,5,5]).expand(len(R),7),K); return c,th,m,t
def blade_mass(c,t,R,B): return 1e3*1550*.68*(c*c*t/100).sum(-1)*DX*R*B+2.5
def run(cases,steps=280,bat="4S1P 21700 P50B",verbose=True):
    p=load();N=len(cases);D=torch.tensor([float(a[0]) for a in cases]);B=torch.tensor([float(a[1]) for a in cases]);w=torch.tensor([float(a[2]) for a in cases])
    R=D*.0254/2
    v={'c':torch.zeros(N,7)+torch.tensor([.3,.4,.3,0.,-.4,-1.,-1.6]),'t':torch.tensor([20.,17,13.5,10.5,9,8,7]).repeat(N,1),'m':torch.zeros(N,7),
       'r':torch.log(2600*15/D*torch.sqrt(2/B))}
    [x.requires_grad_(True) for x in v.values()]
    opt=torch.optim.Adam([{'params':[v['c'],v['m']],'lr':.04},{'params':[v['t']],'lr':.12},{'params':[v['r']],'lr':.008}])
    sch=torch.optim.lr_scheduler.CosineAnnealingLR(opt,steps,eta_min=1e-4)
    mb,Wh,Vn,Rb=BAT[bat]
    for k in range(steps):
        opt.zero_grad();rpm=torch.exp(v['r']);c,th,m,t=unpack(v,R);o=bem(p,R,B,rpm,c,th,m,t)
        auw=sum(M_FIXED.values())+mb+PAY+4*(.0535*arm_len(D)+blade_mass(c,t,R,B))
        Treq=auw/4e3*9.81
        dB,_,_=noise(o,R,B,rpm,c);Q=o['Q']*QCAL
        I=Q*400*2*PI/60+.2;Pe=(rpm/400+I*.359)*I
        L=dB+w*10*torch.log10(Pe/25)+4000*(o['T']/Treq-1)**2+.5*torch.relu(o['a']-7).pow(2).sum(-1)+.5*torch.relu(1.-o['a']).pow(2).sum(-1)
        L=L+40*((c[:,1:]-c[:,:-1])/R[:,None]*10).relu()[:,8:].sum(-1)+.02*((v['t'][:,2:]-2*v['t'][:,1:-1]+v['t'][:,:-2])**2).sum(-1)
        L.sum().backward();opt.step();sch.step()
    with torch.no_grad():
        rpm=torch.exp(v['r']);c,th,m,t=unpack(v,R);o=bem(p,R,B,rpm,c,th,m,t);dB,to,bb=noise(o,R,B,rpm,c)
        out=[]
        for i in range(N):
            q=o['Q'][i].item()*QCAL;n=rpm[i].item();bm=blade_mass(c,t,R,B)[i].item()
            auw=(sum(M_FIXED.values())+mb+PAY+4*(.0535*arm_len(D[i])+bm)).item()
            kv=400 if Vn<16 else 300
            Pe=motor(kv,n,q)[0]/.95;Ptot=4*Pe+6
            # full-throttle point: thrust, torque ~ rpm^2, 15% extra loss, sagged pack
            lo,hi=n,4*n
            for _ in range(50):
                x=(lo+hi)/2;I=(q*(x/n)**2*kv*2*PI/60+.2)*1.0;Vneed=x/kv+I*MOT[kv]['R']*1.35;Ib=4*Vneed*I*1.15/Vn;Vhave=Vn-Ib*Rb
                lo,hi=(x,hi) if (Vneed<Vhave and I<MOT[kv]['Imax']) else (lo,x)
            tw=(lo/n)**2*(o['T'][i].item()*4/9.81*1e3)/auw
            out.append(dict(D=D[i].item(),B=int(B[i]),w=w[i].item(),rpm=n,T=o['T'][i].item(),Terr=o['T'][i].item()/(auw/4e3*9.81)-1,Q=q,dBA=dB[i].item(),tone=to[i].item(),bb=bb[i].item(),Pe=Pe,Ptot=Ptot,min=Wh*.8/Ptot*60,AUW=auw,empty=auw-PAY,prop=bm,TW=tw,tip=n*PI/30*R[i].item(),amax=o['a'][i].max().item(),FM=(o['T'][i]**1.5/torch.sqrt(2*RHO*PI*R[i]**2)/(o['P'][i]*QCAL)).item(),
              c=(c[i]*1e3).tolist(),th=th[i].tolist(),m=m[i].tolist(),t=t[i].tolist()))
    return out
def baseline(D,pt,T,kv=400):
    p=load();R,c,th=stock(D,pt);n=torch.tensor([2800.])
    f=torch.ones(1,22)
    for _ in range(12): o=bem(p,R*torch.ones(1),2*torch.ones(1),n,c[None],th[None],5*f,6*f);n=n*torch.sqrt(T/o['T'])
    return dict(D=D,rpm=n.item(),dBA=[x.item() for x in noise(o,R*torch.ones(1),2*torch.ones(1),n,c[None])],Pe=motor(kv,n.item(),o['Q'].item()*QCAL)[0]/.95)
if __name__=="__main__":
    bat=sys.argv[2] if len(sys.argv)>2 else "4S1P 21700 P50B"
    cs=json.loads(sys.argv[1]); r=run(cs,bat=bat)
    for x in r: print("D%g B%d w%g rpm%5.0f tip%4.0f T%.2fN(%+.1f%%) %.1fdBA (tone %.1f bb %.1f) Pe%.1fW %.0fmin AUW%.0f empty%.0f prop%.0f T/W%.2f a%.1f FM%.2f"%(x['D'],x['B'],x['w'],x['rpm'],x['tip'],x['T'],100*x['Terr'],x['dBA'],x['tone'],x['bb'],x['Pe'],x['min'],x['AUW'],x['empty'],x['prop'],x['TW'],x['amax'],x['FM']))
    json.dump(r,open(sys.argv[3],"w"))
