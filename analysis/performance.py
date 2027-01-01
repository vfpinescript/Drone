"""Final numbers from real CAD masses: trim hover RPM, power, endurance, noise, thrust margin, rotor stress."""
import json,torch,math
from optimise import *
r=json.load(open("chosen_rotor.json"));m=json.load(open("../cad/masses.json"));g=lambda k:m[k]["mass"]*m[k]["qty"]
B={"motors 4x MN4004 KV400":212,"battery 4S1P P50B incl. wrap/leads":300,"rotors":2*(m["rotor_ccw"]["mass"]+m["rotor_cw"]["mass"]),"prop clamps (est.)":6,"carbon arms":g("arm_carbon"),"legs + feet":g("leg")+4,
 "metal: hub":g("hub_half"),"metal: motor mounts":g("motor_mount"),"metal: spool flange + truss":g("spool_flange")+g("spool_truss_left")+g("spool_truss_right"),
 "body shell, hatch, rim, tray, cradle, cuffs":g("body_shell")+g("battery_hatch")+g("tail_rim")+g("avionics_tray")+g("arm_cuff")+4,"spool core, cover, fibre guide":g("spool_core")+g("spool_cover_clear")+g("fibre_guide"),
 "500 m fibre + pigtail":25,"media converter + SFP + plug (est.)":34,"video computer, no RJ45 (est.)":14,"flight controller":10,"4-in-1 ESC":14,"power board":12,"GNSS + flow sensor":4.5+6,"backup receiver":2,"wiring + connectors":32,"fasteners":16}
TUR={"metal: turret plates + yokes":g("turret_upper_plate")+g("turret_lower_plate")+g("pan_yoke")+g("roll_yoke"),"pod shell":g("camera_pod_shell")+g("camera_pod_face"),"3 gimbal motors (est.)":75,"thermal camera":10,"night-vision camera (est.)":10,"infrared camera + lamp ring (est.)":13,"gimbal controller, USB hub, wiring (est.)":15,"dampers, standoffs, screws (est.)":10}
tur=sum(TUR.values());print("camera turret %.0f g: "%tur,{k:round(v,1) for k,v in TUR.items()})
empty=sum(B.values());p=load();R=torch.tensor([r["D"]*.0254/2]);N=torch.ones(1);c,th,mm,t=[torch.tensor(r[k])[None]*(1e-3 if k=="c" else 1) for k in("c","th","m","t")]
def hover(auw):
    T=auw/4e3*9.81;n=torch.tensor([2000.])
    for _ in range(12):o=bem(p,R,3*N,n,c,th,mm,t);n=n*torch.sqrt(T/o["T"])
    d=noise(o,R,3*N,n,c);Q=o["Q"].item()*QCAL;Pe=motor(400,n.item(),Q)[0]/.95;P=4*Pe+6
    return n.item(),Q,P,72*.8/P*60,[x.item() for x in d],T
out={"mass_budget_g":{k:round(v,1) for k,v in B.items()},"empty_g":empty,"turret_g":tur,"turret_budget_g":{k:round(v,1) for k,v in TUR.items()}}
print("empty %.0f g"%empty)
for pay in(0,round(tur),500):
    n,Q,P,mi,d,T=hover(empty+pay)
    lo,hi=n,4*n
    for _ in range(50):
        x=(lo+hi)/2;I=Q*(x/n)**2*400*2*PI/60+.2;Vn=x/400+I*.359*1.35;ok=Vn<14.4-4*Vn*I*1.15/14.4*.0512 and I<12;lo,hi=(x,hi) if ok else (lo,x)
    tw=(lo/n)**2;b={k:baseline(D,pt,T) for k,D,pt in(("stock 15x5",15,5),("stock 16x5.4",16,5.4))}
    print("payload %d: AUW %.0f rpm %.0f BPF %.0f Hz P %.0f W hover %.0f min T/W %.2f dBA@10m %.1f | "%(pay,empty+pay,n,n/20,P,mi,tw,d[0])+", ".join("%s %.1f dBA %.0fW"%(k,v["dBA"][0],4*v["Pe"]+6) for k,v in b.items()),"max thrust/motor N %.1f @%.0f rpm"%(T*tw,lo))
    out[str(pay)]=dict(auw=empty+pay,rpm=n,power_W=P,hover_min=mi,tw=tw,dBA_10m=d[0],max_rpm=lo,stock={k:v["dBA"][0] for k,v in b.items()})
# rotor root stress at max rpm
rm=out["500"]["max_rpm"]*PI/30;xs=XS*R;A=c[0]**2*t[0]/100*.68;dr=(DX*R).item()
for nm,rho,lim in(("moulded carbon",1550,400),("printed nylon-CF",1150,50)):
    Fc=(rho*A*xs*rm**2*dr).sum().item();ct=out["500"]["tw"]*hover(empty+500)[5]/3;Mb=ct*.72*R.item()-ct*.16*R.item()
    i=0;ch,tt=c[0,i].item(),c[0,i].item()*t[0,i].item()/100;print(nm,"root: centrifugal %.0f N -> %.0f MPa, bending %.0f MPa (limit ~%d)"%(Fc,Fc/A[i].item()/1e6,Mb/(0.08*ch*tt**2)/1e6,lim))
for nm,EI,w in(("carbon arm",52.7,.0535),("printed metal arm",70e9*PI/64*(.012**4-.0104**4),.0752)):
    l=.217;mm_=.053+m["rotor_cw"]["mass"]/1e3+m["motor_mount"]["mass"]/1e3+.0026+.24*w*l;f=math.sqrt(3*EI/l**3/mm_)/2/PI;print(nm,"first bending %.0f Hz, tip deflection at 13.3 N %.2f mm"%(f,13.3*l**3/3/EI*1e3))
json.dump(out,open("performance.json","w"),indent=1);print(out["mass_budget_g"])
