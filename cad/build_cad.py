"""CaveWren V2 assembly. freecadcmd build_cad.py -> parts/ (STEP+STL), CaveWren.FCStd, STEP assembly, meshes for rendering.
Flight frame: x forward, y left, z up, origin at the hub centre."""
import sys,os,json,math,functools;print=functools.partial(print,flush=True);STAGE=os.environ.get('STAGE','mesh parts clash doc');sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import faulthandler;faulthandler.dump_traceback_later(int(os.environ.get("TRACE","900")),exit=False,file=sys.stderr)
import FreeCAD as App,Part,MeshPart,numpy as np
from printed_core import *
import printed_core as pc
from vendor import *
import vendor as vd
SQ=math.sqrt(.5);MZ=9.
def dirv(k):a=math.radians(45+90*k);return math.cos(a),math.sin(a)
# ------------- body shell ------------------------------------------------------
ST=[(114,3,3,24),(110,13,9,24),(100,22,15,25),(80,30.5,22.5,27),(50,35.5,28,29),(10,37,30.5,30),(-30,37,30.5,30),(-70,34.5,27.5,28.5),(-100,30,22,27)]
def sup(x,w,h,z,n=2.5,N=40):
    p=[];
    for i in range(N):
        a=2*math.pi*i/N;c,s=math.cos(a),math.sin(a);p.append(V(x,w*math.copysign(abs(c)**(2/n),c),z+h*math.copysign(abs(s)**(2/n),s)))
    b=Part.BSplineCurve();b.interpolate(p,PeriodicFlag=True);return Part.Wire(b.toShape())
def hull(d,ext=0):
    S=[(x-(d if i==0 else 0)-(ext if i==len(ST)-1 else 0),max(w-d,1.2),max(h-d,1.2),z) for i,(x,w,h,z) in enumerate(ST)];return Part.makeLoft([sup(*s) for s in S],True,False)
def shell():
    T=.8;o=hull(0);s=o.cut(hull(T,2)).cut(box(-120,120,-60,60,-60,7.6))
    for g in(1,-1):                                       # cooling louvres, arm-root scallops
        for i in range(5):
            v=box(0,2.2,-20,20,0,11);v.rotate(V(0,0,0),V(0,1,0),28);v.translate(V(52+6.2*i,g*40,15+.9*i));s=s.cut(v)
        for i in range(4):
            v=box(0,2.2,-20,20,0,9);v.rotate(V(0,0,0),V(0,1,0),-28);v.translate(V(-64-6*i,g*40,14));s=s.cut(v)
    rel=Part.makeCompound([cyl(3.,6.,(r*math.cos(math.radians(45+90*k))-g*9*math.sin(math.radians(45+90*k)),r*math.sin(math.radians(45+90*k))+g*9*math.cos(math.radians(45+90*k)),5)) for k in range(4) for r in(33.75,74.75) for g in(1,-1)]);s=s.cut(rel).cut(box(-130,-96.5,-60,60,0,90))
    s=s.cut(box(104,118,-9,9,22.8,24.4))                   # nose status-light slot
    hv=box(-58,28,-60,60,38,80);hv=hv.makeFillet(7,[e for e in hv.Edges if abs(e.tangentAt(e.FirstParameter).y)>.9 and e.BoundBox.ZMax<39]);hatch=s.common(hv)
    hv2=box(-58.35,28.35,-60,60,37.65,80);hv2=hv2.makeFillet(7.3,[e for e in hv2.Edges if abs(e.tangentAt(e.FirstParameter).y)>.9 and e.BoundBox.ZMax<39]);return s.cut(hv2),hatch
def rim():return hull(-.5).cut(hull(1.0,2)).common(box(-100,-96.5,-60,60,7.6,80))
def tray():
    f=Part.Face(hull(1.45).slice(V(0,0,1),7.7)[0]);s=f.extrude(V(0,0,1.2));s.translate(V(0,0,-.1));s=s.common(box(-96,106,-60,60,0,40)).cut(Part.makeCompound([cyl(3.,6.,(r*math.cos(math.radians(45+90*k))-g*9*math.sin(math.radians(45+90*k)),r*math.sin(math.radians(45+90*k))+g*9*math.cos(math.radians(45+90*k)),5)) for k in range(4) for r in(33.75,74.75) for g in(1,-1)]))
    c=[]
    for i in range(14):
        for j in(-1,0,1):
            x,y=-84+13.5*i+(6.7 if j else 0),j*12.5;h=Part.Face(Part.makePolygon([V(x+4.9*math.cos(math.radians(60*k+30)),y+4.9*math.sin(math.radians(60*k+30)),0) for k in range(7)])).extrude(V(0,0,20))
            if x<92:c.append(h)
    s=s.cut(Part.makeCompound(c)).cut(Part.makeCompound([cyl(1.65,20,(49.5,0,0)),cyl(1.65,20,(-49.5,0,0))]))
    posts=[cyl(2.6,z1-8.8,(x,y,8.7)).cut(cyl(1.0,z1,(x,y,6))) for x,y,z1 in [(50+a*15.25,b*15.25,12.) for a in(1,-1) for b in(1,-1)]+[(-74.5+a*16.5,b*23.,14.) for a in(1,-1) for b in(1,-1)]]
    return s.multiFuse(posts)
def cradle():                                          # holds the media converter above the power board
    A=[]
    for a in(1,-1):
        for b in(1,-1):
            p,q=(-74.5+a*16.5,b*23.),(-73+a*20,b*13.2);A+=[cyl(2.5,11.4,(p[0],p[1],15.6)),cyl(2.4,1.8,(q[0],q[1],25.2))];d=V(q[0]-p[0],q[1]-p[1],0);r=box(0,d.Length,-1.5,1.5,24.8,26.6);r.rotate(V(0,0,0),V(0,0,1),math.degrees(math.atan2(d.y,d.x)));r.translate(V(p[0],p[1],0));A.append(r)
    for b in(1,-1):A.append(box(-91,-58,b*23-1,b*23+1,25,26.6))
    c=Part.makeCompound([cyl(1.05,40,(-74.5+a*16.5,b*23.,0)) for a in(1,-1) for b in(1,-1)]+[cyl(.9,40,(-73+a*20,b*13.2,0)) for a in(1,-1) for b in(1,-1)]);return [x.cut(c) for x in (fuse(A[0:3]+A[6:9]+[A[12]]),fuse(A[3:6]+A[9:12]+[A[13]]))]
# ------------- fibre pod --------------------------------------------------------
TILT=12.;PP=App.Placement(V(-34,0,-44),App.Rotation(V(0,1,0),-90-TILT))      # local z -> aft and down
def pod_bobbin():
    s=cyl(20,40).cut(cyl(19,60,(0,0,-5)));s=s.fuse(cyl(27.1,1.2,(0,0,0)).cut(cyl(19,4,(0,0,-1))));lip=Part.makeTorus(20.,1.3,V(0,0,40),V(0,0,1)).cut(cyl(19,60,(0,0,-5)));s=s.fuse(lip)
    sg=1 if PP.Rotation.multVec(V(1,0,0)).z>0 else -1;sad=box(min(-19.3*sg,-15*sg),max(-19.3*sg,-15*sg),-3.2,3.2,6,36).cut(cyl(1.7,60,(-14.6*sg,0,0)));return s.fuse(sad)
def pod_cone():
    pts=[(32,0),(32.,30),(31,42),(26.5,55),(18,68),(9.5,79),(6.6,86)];
    def prof(d):
        b=Part.BSplineCurve();b.interpolate([V(r-d,0,z) for r,z in pts]);return b.toShape()
    def sol(d,a=0,bz=0):
        e=prof(d);p0,p1=V(pts[0][0]-d,0,pts[0][1]),V(pts[-1][0]-d,0,pts[-1][1]);w=Part.Wire([Part.makeLine(V(0,0,p0.z-a),V(p0.x,0,p0.z-a))]+([Part.makeLine(V(p0.x,0,p0.z-a),p0)] if a else [])+[e,]+([Part.makeLine(p1,V(p1.x,0,p1.z+bz))] if bz else [])+[Part.makeLine(V(p1.x,0,p1.z+bz),V(0,0,p1.z+bz)),Part.makeLine(V(0,0,p1.z+bz),V(0,0,p0.z-a))]);return Part.Face(w).revolve(V(0,0,0),V(0,0,1),360)
    s=sol(0).cut(sol(.7,1,1)).fuse(Part.makeTorus(6.5,1.5,V(0,0,86),V(0,0,1)));bo=[cyl(2.1,6,(29.5*math.cos(math.radians(60*k+30)),29.5*math.sin(math.radians(60*k+30)),0)) for k in range(6)]
    return s.multiFuse(bo).common(cyl(32.01,120,(0,0,-1))).cut(Part.makeCompound([cyl(.95,5,(29.5*math.cos(math.radians(60*k+30)),29.5*math.sin(math.radians(60*k+30)),-.5)) for k in range(6)]))
def pod_flange():                                        # metal: carries bobbin + clear cone, spokes leave the splice visible
    s=cyl(33.2,1.6,(0,0,-1.6)).cut(cyl(27.3,4,(0,0,-3))).fuse(cyl(20.5,1.4,(0,0,-1.4)).cut(cyl(15.5,4,(0,0,-3))))
    sp=[box(15.6,30,-1.6,1.6,-1.5,0).transformed(P(an=45+90*k).toMatrix()) for k in range(4)];ears=[cyl(4.2,3,(0,g*37,-3)).fuse(box(-3,3,min(g*31,g*37),max(g*31,g*37),-1.6,0)) for g in(1,-1)];s=s.multiFuse(sp+ears)
    return s.cut(Part.makeCompound([cyl(1.3,8,(0,g*37,-5)) for g in(1,-1)]+[cyl(1.1,8,(29.5*math.cos(math.radians(60*k+30)),29.5*math.sin(math.radians(60*k+30)),-5)) for k in range(6)]))
def strut(a,b,r=1.7):d=V(*b)-V(*a);return Part.makeCylinder(r,d.Length,V(*a),d)
def pod_truss():
    A=[];C=[]
    for g in(1,-1):
        e=PP.multVec(V(0,g*37,-3));ax=PP.Rotation.multVec(V(0,0,1));pad=Part.makeCylinder(4.2,2.2,e-ax*2.2,ax);A.append(pad);C.append(Part.makeCylinder(1.3,16,e-ax*8,ax))
        m=e-ax*1.4
        for x,y,r in((0,49.5,1.65),(-59.22,46.49,1.35)):
            q=(x,g*y,-9.2);A+=[cyl(4.4,2.0,(x,g*y,-8.9)),strut((x+(-3.8 if x==0 else 3.8)*.6,g*(y-1.2),-8.2),(m.x,m.y+g*1.2,m.z),1.6)];C.append(cyl(r,10,(x,g*y,-12)))
            C.append(cyl(3.,8,(x,g*y,-17)))
    L=[A[:5],A[5:]];c=Part.makeCompound(C);return [fuse(l).cut(c) for l in L]
# ------------- fibre path ---------------------------------------------------------
CZ=27.;SF=(-73,0,CZ)                                     # converter board pose
def conv(p):return V(SF[0]-p[0],-p[1],SF[2]+p[2])        # board rotated 180 deg: port faces aft
TIP=conv((-16.5+44.9,-3.,1.6+4.7));RY=TIP.y
def fibre_paths():
    z0=TIP.z;ub=PP.multVec;x1=TIP.x-35;R=21.
    a=[(x1+1,RY,z0),(x1-6,RY,z0)]+[(x1-8-R*math.sin(t),RY*(1-t/math.pi)+0,z0-R+R*math.cos(t)) for t in[math.pi*i/8 for i in range(1,8)]]
    zb=z0-2*R;a+=[(x1-8,0,zb)];n=PP.Rotation.multVec(V(1,0,0));n=n if n.z>0 else n*-1
    f=lambda s,r:tuple(ub(V(0,0,s))+n*r)
    a+=[f(36,35.2),f(18,35.2),f(4,35.2)]
    c=ub(V(0,0,-3))+n*((35.2-14.6)/2);d=PP.Rotation.multVec(V(0,0,-1));H=(35.2+14.6)/2   # half-ellipse into the spool core
    for t in[math.pi*i/8 for i in range(0,9)]:q=c+n*(H*math.cos(t))+d*(16.5*math.sin(t));a.append((q.x,q.y,q.z))
    a.append(f(10,-14.6));return a
# ------------- turret: three-axis gimbal -------------------------------------------------
GX=50.;GZ=-82.5
def sweep_bar(pts,w,t,up):
    b=Part.BSplineCurve();b.interpolate([V(*p) for p in pts]);e=b.toShape();p0=e.valueAt(e.FirstParameter);d=e.tangentAt(e.FirstParameter);u=V(*up);s=d.cross(u).normalize();u=s.cross(d).normalize()
    c=Part.makePolygon([p0+s*(w/2)+u*(t/2),p0-s*(w/2)+u*(t/2),p0-s*(w/2)-u*(t/2),p0+s*(w/2)-u*(t/2),p0+s*(w/2)+u*(t/2)]);return Part.Wire([e]).makePipeShell([c],True,True)
def damper_plates():
    pts=[(49.5,0),(0,49.5),(0,-49.5)];hubc=cyl(20,1.2,(GX,0,0));a=hubc
    for p in pts:a=a.fuse(cyl(4.6,1.2,(p[0],p[1],0)))
    for g in(1,-1):
        d=V(0-GX,g*49.5,0);b=box(0,d.Length,-3.2,3.2,0,1.2);b.rotate(V(0,0,0),V(0,0,1),math.degrees(math.atan2(d.y,d.x)));b.translate(V(GX,0,0));a=a.fuse(b)
    a=a.fuse(cb(0,0,0,6,99,1.2));D=[(GX+15.9*math.cos(t),15.9*math.sin(t)) for t in(.785,2.356,3.927,5.498)]
    cut=[cyl(1.65,5,(p[0],p[1],-1)) for p in pts]+[cyl(2.2,5,(x,y,-1)) for x,y in D]+[cyl(6,5,(GX+2,0,-1))];a=a.cut(Part.makeCompound(cut))
    b=cyl(20.,1.2,(GX,0,0)).cut(Part.makeCompound([cyl(2.2,5,(x,y,-1)) for x,y in D]+[cyl(4.5,5,(GX,0,-1))]+[cyl(1.1,5,(GX+9.5*math.cos(t),9.5*math.sin(t),-1)) for t in(0,1.571,3.142,4.712)]))
    a.translate(V(0,0,-20));b.translate(V(0,0,-30));return a,b,D
def yokes():
    rx=2.;y1=sweep_bar([(GX+9,0,-45.2),(GX-20,0,-45.4),(GX-40,0,-48.5),(rx-4.3,0,-58),(rx-5.,0,GZ-3)],15,2.2,(0,0,1)).fuse(cyl(13,2.2,(GX,0,-46.2))).fuse(cyl(13,2.2,(rx-6.2,0,GZ),(1,0,0)))
    y1=y1.cut(cyl(4,9,(GX,0,-50)));fx=rx+9.6
    y2=sweep_bar([(fx+1,-7,GZ),(fx+1.2,16,GZ),(fx+1.5,36,GZ),(fx+7,49,GZ),(fx+20,56.3,GZ),(GX-8,57.6,GZ),(GX+7,57.6,GZ)],15,2.2,(1,0,0)).fuse(cyl(13,2.2,(fx-.3,0,GZ),(1,0,0))).fuse(cyl(13,2.2,(GX,56.4,GZ),(0,1,0)))
    return y1,y2,rx
def arm_cuff():
    s=Part.makeLoft([Part.Wire(Part.makeCircle(r,V(x,0,0),V(1,0,0))) for x,r in((83.5,9.6),(90,9.4),(100,8.2),(112,6.9))],True,False);return s.cut(cyl(6.05,60,(70,0,0),(1,0,0)))
def leg_fairing():return Part.makeCone(3.3,2.9,20,V(0,0,0),V(0,0,-1)).cut(cyl(2.52,60,(0,0,-40)))
# ============================== build ==============================
if __name__=="__main__" or True:
    OUT=HERE+"/cad/parts";C=[]                          # C: (component, group, [(shape,mat)])
    def add(n,g,it,*pl):C.append((n,g,mv(it,*pl) if pl else it))
    hub=hub_half();mm=motor_mount();ro,_=rotor();rom=ro.mirror(V(0,0,0),V(0,1,0));R45=P(an=45);flip=P(0,0,0,(1,0,0),180)
    armL=RM+14-27.5;arm=tube(6,5,armL,27.5);leg=cyl(2.5,134).cut(cyl(1.5,136,(0,0,-1)));body,hatch=shell();tr=tray();bob=pod_bobbin();con=pod_cone();fl=pod_flange();flw=fl.transformed(PP.toMatrix(),True);tl,tr2=[q.cut(flw) for q in pod_truss()];pa,pb,D=damper_plates();y1,y2,rx=yokes();cuff=arm_cuff();rm_=rim()
    ball=camera_ball()
    add("Hub, lower half","frame",[(hub,"alu_print")],R45);add("Hub, upper half","frame",[(hub,"alu_print")],flip,R45)
    bolts=[]
    for k in range(4):
        for m in(33.75,74.75):
            for g in(1,-1):bolts+=mv(screw(1.25,12,(m,9*g,6.9)),P(an=45+90*k))
    add("Hub screws","frame",bolts)
    for k in range(4):
        c,s=dirv(k);A=P(an=45+90*k);n=("front left","rear left","rear right","front right")[k];B=P(RM*c,RM*s,0,(0,0,1),45+90*k+180)
        add(f"Arm, {n}","arms",[(arm,"carbon")],A);add(f"Arm cuff, {n}","arms",[(cuff,"nylon")],A);add(f"Motor mount, {n}","arms",[(mm,"alu_print")]+screw(1.25,9,(-9,4.3,-BORE-3.6),(0,1,0)),B)
        add(f"Motor, {n}","propulsion",motor(),P(RM*c,RM*s,MZ,(0,0,1),45+90*k));add(f"Rotor, {n}","rotors",[(ro if k%2 else rom,"carbon_gloss")]+prop_clamp()+[(cyl(8,1.,(0,0,-3.55)).cut(cyl(2.1,3,(0,0,-4))),"alu")],P(RM*c,RM*s,29.6,(0,0,1),[20,75,-10,35][k]))
        L=(RM-8);add(f"Leg, {n}","legs",[(leg,"carbon")]+mv(foot(),P(0,0,-3)),P(L*c,L*s,-141))
        w=[]
        for j in(-1,0,1):w+=tube_path([(RM+6,j*2.,0),(RM+15,j*2.4,.5),(RM+21.5,j*3,4.5),(RM+23.5,j*3.2,9.5),(RM+19,j*3,12.3),(RM+14,j*2.6,12.4)],.85,("wire_black","wire_red","wire_yellow")[j+1])[0]
        add(f"Motor wires, {n}","wiring",w,A);col="led_green" if k==3 else "led_red" if k==0 else "led_white"
        add(f"Position light, {n}","arms",[(cb(RM-22,0,-7.6,9,4.,1.4),"pcb_black"),(cb(RM-22,0,-8.2,4,2.6,.7),col)],A)
    skin=hull(-.05).cut(hull(.02,2));dec=[]
    for g in(1,-1):
        for s_,_m in text("CAVEWREN",7.5,0,0,0,th=60):dec+=[(q.common(skin),"silk") for q in mv([(s_,"x")],P(0,0,0,(1,0,0),90),P(an=180 if g>0 else 0),P(-16,0,30)) for q in [q[0].common(box(-200,200,0,80,-90,90) if g>0 else box(-200,200,-80,0,-90,90))]]
    add("Body shell","shell",[(body,"shell")]+dec);add("Battery hatch","shell",[(hatch,"shell")]);add("Tail rim","shell",[(rm_,"accent")]);add("Avionics tray","avionics",[(tr,"nylon")])
    add("Nose light","shell",[(hull(.9).cut(hull(2.,0)).common(box(101,118,-9,9,22.8,24.4)),"led_white")])
    add("Battery, 4S1P Li-ion","power",battery(),P(-10,0,9.4));add("GNSS receiver","avionics",gps(),P(2,0,60.95))
    E0=P(50,0,12.);add("4-in-1 motor controller","avionics",esc(),E0);add("Flight controller","avionics",fc(),P(50,0,20.5));add("Video computer","avionics",sbc(),P(69.5,0,32.2,(0,0,1),180))
    so=[]
    for x,y in H305:so+=[(cyl(2.4,6.9,(50+x,y,13.6)),"alu"),(cyl(2.4,10.1,(50+x,y,22.1)),"alu")]+screw(1.4,3,(50+x,y,32.2))*0
    add("Board standoffs","avionics",so)
    add("Converter cradle","avionics",[(c,"nylon") for c in cradle()]+sum([screw(1.,5,(-74.5+a*16.5,b*23.,27.)) for a in(1,-1) for b in(1,-1)],[])+sum([screw(.9,4,(-73+a*20,b*13.2,CZ+1.6)) for a in(1,-1) for b in(1,-1)],[]))
    add("Media converter (fibre to Ethernet)","fibre",converter(),P(SF[0],SF[1],SF[2],(0,0,1),180))
    add("Fibre plug, LC/UPC (blue)","fibre",lc_plug(),P(TIP.x,TIP.y,TIP.z,(0,0,1),180))
    fp=fibre_paths();pig,e=tube_path(fp,.45,"fibre_yellow");print("fibre pigtail: length %.0f mm, tightest bend radius %.1f mm (G.657.A2 limit 7.5)"%(e.Length,min_radius(e)))
    u=PP.multVec;pg2=pig;up=1 if PP.Rotation.multVec(V(1,0,0)).z>0 else -1
    add("Fibre pigtail, 0.9 mm buffer","fibre",pg2);add("Fusion-splice sleeve","fibre",[(cyl(1.5,26,(-14.6*up,0,9)),"splice"),(cyl(.5,26.4,(-15.1*up,0,8.8)),"steel")],PP)
    add("Spool, 500 m bare fibre","fibre",[(cyl(26.6,37.1,(0,0,1.3)).cut(cyl(20.05,60,(0,0,0))),"fibre_wound")],PP);add("Spool core","fibre",[(bob,"nylon_white")],PP);add("Spool cover, clear","fibre",[(con,"clear")],PP)
    fs=[]
    for k in range(6):a=math.radians(60*k+30);fs+=screw(.9,5,(29.5*math.cos(a),29.5*math.sin(a),-1.6),(0,0,-1))
    add("Spool flange","frame",[(fl,"alu_print")]+fs,PP);add("Spool truss, left","frame",[(tl,"alu_print")]);add("Spool truss, right","frame",[(tr2,"alu_print")])
    add("Payout fibre, 0.25 mm","fibre",tube_path([tuple(u(V(26.6,0,20))),tuple(u(V(24.5,0,41))),tuple(u(V(14,0,62))),tuple(u(V(3,0,82))),tuple(u(V(0,0,100))),(-190,0,-88),(-330,4,-112),(-560,20,-138)],.22,"fibre_raw")[0])
    gp=[V(*p) for p in fp[1:12]];gd=tube_path([tuple(p) for p in gp],2.3,"accent")[0][0][0].solid()
    gr=tube_path([tuple(V(*p)) for p in fp[0:13]],.75,"x")[0][0][0].solid();slot=[]
    gc=gd.cut(gr)
    sl=Part.makeCompound([cyl(200,1.2,(0,0,0))]);yy=0.
    boom=sweep_bar([tuple(V(*fp[8])+V(6,0,-1.9)),tuple(V(*fp[9])+V(0,0,-1.9)),tuple((V(*fp[9])+V(*fp[10]))*.5+V(0,0,-2.6)),tuple(V(*fp[10])+V(0,0,-2.4)),tuple(V(*fp[11])+V(0,0,-2.2))],5,1.6,(0,0,1))
    gs=gc.fuse(boom).cut(gr)                              # 1.5 mm bore, opened along one side so the fibre lifts out
    bx=None
    c0=V(fp[1][0]-2,0,TIP.z-21);slab=box(c0.x-60,c0.x+70,.0,5,c0.z-30,c0.z+30);slit=tube_path([tuple(V(*p)+V(0,-1.7,0)) for p in fp[0:13]],1.35,"x")[0][0][0].solid()
    gs=gs.cut(slit).cut(con.transformed(PP.toMatrix(),True))
    gs=max(gs.Solids,key=lambda q:q.Volume)
    add("Fibre bend guide","fibre",[(gs,"accent")])
    # turret
    add("Turret upper plate","turret",[(pa,"alu_print")]);add("Turret lower plate","turret",[(pb,"alu_print")]);add("Standoffs, turret","turret",[(cyl(3.,11.9,(x,y,-18.8)),"alu") for x,y in((49.5,0),)]+[(cyl(3.,9.9,(0,y,-18.8)),"alu") for y in(49.5,-49.5)]+sum([screw(1.5,4,(x,y,-20),(0,0,-1)) for x,y in((49.5,0),(0,49.5),(0,-49.5))],[]))
    add("Vibration dampers","turret",[(Part.makeCompound([Part.makeSphere(4.3,V(x,y,-24.4)).common(cb(x,y,-28.8,20,20,8.8)).fuse(cyl(2.1,13,(x,y,-31))) for x,y in D]),"rubber")])
    gm=gimbal_motor();add("Pan motor","turret",gm,P(0,0,0,(1,0,0),180),P(GX,0,-30.1));add("Pan yoke","turret",[(y1,"alu_print")]);add("Roll motor","turret",gimbal_motor(13.5,12.5),P(0,0,0,(0,1,0),90),P(rx-3.4,0,GZ));add("Roll yoke","turret",[(y2,"alu_print")])
    add("Tilt motor","turret",gimbal_motor(13.5,13.5),P(0,0,0,(1,0,0),90),P(GX,55.75,GZ));add("Camera pod","turret",ball,P(0,0,0,(0,1,0),6),P(GX,0,GZ))
    w=[]
    for i,(c_,dy) in enumerate((("fpc",0),)):
        rib=sweep_bar([(97,0,34.3),(101,0,30),(100.5,0,20),(94,0,11),(84,0,5),(74,0,-8),(66,0,-17.5),(56,0,-22),(GX,0,-29)],12,.25,(1,0,0));w.append((rib,"fpc"))
    add("Camera ribbon","wiring",w)
    add("Flow + range sensor","avionics",flow(),P(0,0,0),P(-130*SQ,130*SQ,-6.2,(0,0,1),45));add("Backup receiver antenna","avionics",[(cyl(.7,58,(0,0,0),(0,0,-1)),"wire_black"),(cyl(1.5,30,(0,0,-28),(0,0,-1)),"wire_grey"),(cb(0,0,-1,12,10,3.5),"nylon")],P(-130*SQ,-130*SQ,-8.8,(0,0,1),45))
    # wiring loom
    w=[]
    for g in(1,-1):
        for j in range(3):
            y=g*(3.2+3.1*j);r=[(50+y*1.0,g*16.6,13.8)]
            w+=tube_path([(50+(-1)*(3.2+3.1*j),g*16.6,13.9),(50-(3.2+3.1*j),g*19.5,13.2),(62-j*1.5,g*23.,9.),(63-j*1.5,g*18,3.5),(54,g*(10+1.9*j),0),(40,g*(7.5+1.9*j),0),(27,g*(9+1.5*j),0),(17+1.5*j,g*(13.+0*j),0),(20,g*19.9,0),(27+j*.6,g*(27+j*.6),0)],.85,("wire_black","wire_red","wire_yellow")[j])[0]
            w+=tube_path([(50+(3.2+3.1*j),g*16.6,13.9),(50+(3.2+3.1*j),g*19.5,13.2),(66+j*1.5,g*24.,8.5),(66-j*1.5,g*19,1.5),(54,g*(11+1.9*j),-2.),(36,g*(5+1.7*j),-2.),(10,g*(3+1.7*j),-1.),(-10,g*(8+1.5*j),0),(-20,g*19.9,0),(-27-j*.6,g*(27+j*.6),0)],.85,("wire_black","wire_red","wire_yellow")[j])[0]
    add("Motor phase wires","wiring",w)
    w=[];x3=mv(xt30(),P(22.6,0,0),P(0,0,0));add("XT30 main connector","power",xt30(),P(14,-27.8,26,(0,0,1),0))
    w+=tube_path([(22,-12,40),(25.5,-16,38),(25.6,-24,32),(24.5,-27.,28),(34.5,-26.5,25),(39,-22,20),(41,-19,15.),(36,-10,14.2),(36,-5,14)],1.5,"wire_red")[0]*0
    for dz,c_,sx in((1.25,"wire_red",1),(-1.25,"wire_black",-1)):
        w+=tube_path([(23,-8+sx*4,47),(27,-10+sx*4,46),(28.4,-20,38+dz),(20,-26.5,30+dz),(8,-28,26.5+dz),(4,-28,26+dz),(14.5,-27.8,26+dz)][:5]+[],1.45,c_)[0]*0
        w+=tube_path([(22.,-10+sx*3,42),(25.5,-15+sx*2,42),(24,-23.5,39+dz),(14,-27.2,35+dz),(5,-28.2,30.5+dz),(6,-28.,26.4+dz),(14.5,-27.8,26+dz)],1.4,c_)[0]
        w+=tube_path([(34.5,-27.8,26+dz),(39,-27,24+dz),(41,-24.5,18),(38,-20,14.6),(34.6,-10+sx*2,14.3),(34.2,sx*1.2,14.)],1.4,c_)[0]
    add("Battery leads","wiring",w)
    w=[]
    def loom(n,pts,cols,pitch=.95,ax=(1,0,0)):
        out=[]
        for i in range(n):
            o=V(*ax)*((i-(n-1)/2)*pitch);out+=tube_path([tuple(V(*p)+o) for p in pts],.38,cols[i%len(cols)])[0]
        return out
    # converter GH sockets face -y after rotation: 5V (x=-61) and ETH (x=-72)
    J=lambda x,n:mv(gh_plug(n),P(x,-16.3,CZ+1.6,(0,0,1),180));K=lambda y,n,x=-94.9,an=90:mv(gh_plug(n),P(x,y,15.6,(0,0,1),an))
    Y,Z_=(0,1,0),(0,.3,.95);zp=17.6
    w+=J(-61,2)+J(-72,4)+K(-14.25,2)+K(-2.,4)+K(9.75,6)+K(-4.75,4,-54.1,-90)
    w+=loom(2,[(-61,-18.8,CZ+3.6),(-63,-22.5,CZ+3.),(-72,-25.5,CZ-1),(-88,-25,21),(-97.5,-20.5,18),(-99.5,-15.5,zp),(-97.4,-14.25,zp)],["wire_red","wire_black"],.95,(.4,.5,.75))
    w+=loom(4,[(-72,-18.8,CZ+3.6),(-71,-22.4,CZ+3.5),(-64,-26.2,CZ+4),(-50,-28.,CZ+6),(-20,-27.6,35),(8,-26.2,42),(26,-22.,43.5),(34,-14.,40),(38.5,-4,35.2)],["wire_orange","wire_white","wire_green","wire_grey"],.8,(0,.35,.95))
    w+=loom(6,[(-97.4,9.75,zp),(-100.5,13.,zp),(-98,21,17),(-88,26.4,15.5),(-60,29.,13.),(-20,29.5,12),(20,29.3,12),(36,27.5,15),(43.5,24.5,21),(44.5,20.,24.)],["wire_red","wire_yellow","wire_green","wire_white","wire_grey","wire_black"],.8,(.35,.35,.87))
    w+=loom(4,[(-97.4,-2.,zp),(-101,2.5,zp+.6),(-99.5,13,19.5),(-88,25.7,21),(-60,30.4,19.5),(0,31.,20),(24,29.,26),(32,22,33),(39.5,10,35.3)],["wire_red","wire_green","wire_yellow","wire_black"],.8,(.35,.35,.87))
    w+=loom(4,[(-51.7,-4.75,zp),(-49.3,-9,16.5),(-50,-20,13.5),(-38,-28.3,11.6),(0,-29.5,11.6),(34,-28.5,11.6),(58,-25,8.5),(68,-17,0),(65,-9,-14),(56,-3,-27),(53,0,-31)],["wire_red","wire_orange","wire_black","wire_grey"],.8,(.3,.4,.87))
    add("Wiring looms","wiring",w)
    if 'mesh' in STAGE:
        # ---------- exports ----------
        import pickle;os.makedirs(HERE+"/cad/build",exist_ok=True);D_=[]
        import time as tm
        for n,g,it in C:
            by={};t0=tm.time()
            for s,m in it:
                d=s.BoundBox.DiagonalLength;vv,ff=s.tessellate({"copper":.3,"carbon_gloss":.25,"shell":.12,"clear":.08}.get(m,.03 if d<4 else .06 if d<60 else .1));L=by.setdefault(m,[[],[],0]);L[0]+=[(p.x,p.y,p.z) for p in vv];L[1]+=[(a+L[2],b+L[2],c+L[2]) for a,b,c in ff];L[2]+=len(vv)
            if tm.time()-t0>1.5:print('SLOW',n,round(tm.time()-t0,1),{m:len(x[1]) for m,x in by.items()})
            D_.append((n,g,{m:(np.array(v,np.float32),np.array(f,np.int32)) for m,(v,f,_) in by.items()}))
        pickle.dump(D_,open(HERE+"/cad/build/asm.pkl","wb"));print("TRIS",sum(len(f) for _,_,b in D_ for _,f in b.values()))
    if 'parts' in STAGE:
        # ---------- print files + masses ----------
        prt=dict(hub_half=(hub,AL,2),motor_mount=(mm,AL,4),spool_flange=(fl,AL,1),spool_truss_left=(tl,AL,1),spool_truss_right=(tr2,AL,1),turret_upper_plate=(pa,AL,1),turret_lower_plate=(pb,AL,1),pan_yoke=(y1,AL,1),roll_yoke=(y2,AL,1),
          body_shell=(body,1.02e-3,1),battery_hatch=(hatch,1.02e-3,1),tail_rim=(rm_,1.02e-3,1),avionics_tray=(tr,1.02e-3,1),arm_cuff=(cuff,1.02e-3,4),fibre_guide=(gs,1.02e-3,1),spool_core=(bob,1.02e-3,1),spool_cover_clear=(con,1.2e-3,1),
          camera_pod_shell=(ball[0][0],1.02e-3,1),camera_pod_face=(ball[1][0],1.02e-3,1),arm_carbon=(arm,CF,4),arm_metal_option=(tube(6,5.2,armL,27.5),AL,0),leg=(leg,CF,4),rotor_ccw=(ro,CF,2),rotor_cw=(rom,CF,2))
        M={};import glob
        for f in glob.glob(OUT+"/*"):os.remove(f)
        for k,(s,rho,q) in prt.items():
            ok=s.isValid();ns=len(s.Solids);s.exportStep(f"{OUT}/{k}.step");m=MeshPart.meshFromShape(Shape=s,LinearDeflection=.05,AngularDeflection=.3);m.write(f"{OUT}/{k}.stl")
            M[k]=dict(mass=s.Volume*rho,qty=q,valid=ok,solids=ns,stl_watertight=m.isSolid());print("PART %-20s %6.2f g x%d valid=%s solids=%d watertight=%s"%(k,s.Volume*rho,q,ok,ns,m.isSolid()))
        json.dump(M,open(HERE+"/cad/masses.json","w"),indent=1)
    if 'mesh' in STAGE:                                    # coarse solids for clash.py
        K=[]
        for n,g,it in C:
            if g=="wiring":continue
            L=[]
            for s,m in it:
                if isinstance(s,Tube):continue
                for q in s.Solids:
                    if q.Volume>5:vv,ff=q.tessellate({"copper":.5,"carbon_gloss":.4}.get(m,.12));L.append((np.array([tuple(p) for p in vv],np.float32),np.array(ff,np.uint32)))
            K.append((n,g,L))
        pickle.dump(K,open(HERE+"/cad/build/solids.pkl","wb"));print("SOLIDS")
    if 'doc' in STAGE:
        doc=App.newDocument("CaveWren")
        for n,g,it in C:
            o=doc.addObject("Part::Feature",n.replace(" ","_").replace(",",""));o.Label=n;o.Shape=Part.makeCompound([real(s) for s,_ in it])
        doc.recompute();doc.saveAs(HERE+"/cad/CaveWren.FCStd");Part.export(doc.Objects,HERE+"/cad/CaveWren_assembly.step");print("DONE")
