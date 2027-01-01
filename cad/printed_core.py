"""Structural printed parts + rotor (the hub and mount here are the ones that were stress-checked)."""
import FreeCAD as App,Part,Mesh,MeshPart,json,math,os
V=App.Vector;HERE=os.environ.get("CAVEWREN") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)));OUT=HERE+"/cad/parts";os.makedirs(OUT,exist_ok=True)
rot=json.load(open(HERE+"/analysis/chosen_rotor.json"));polys=json.load(open(HERE+"/structure/skin_polys.json"))
AL,CF,PET,PA=2.67e-3,1.55e-3,1.27e-3,1.15e-3
D=rot["D"]*25.4;RM=D*1.05/math.sqrt(2)                 # motor radius
TR,BORE,SK=6.0,6.075,0.8                                # tube OD/2, socket bore radius, skin
def cyl(r,h,p=(0,0,0),d=(0,0,1)):return Part.makeCylinder(r,h,V(*p),V(*d))
def box(x0,x1,y0,y1,z0,z1):return Part.makeBox(x1-x0,y1-y0,z1-z0,V(x0,y0,z0))
def rz(s,a):s=s.copy();s.rotate(V(0,0,0),V(0,0,1),a);return s
def fuse(L):
    s=L[0].multiFuse(L[1:]) if len(L)>1 else L[0];return s.removeSplitter()
def prism(p,z,h):
    w=Part.makePolygon([V(x,y,z) for x,y in p]+[V(p[0][0],p[0][1],z)]);return Part.Face(w).extrude(V(0,0,h))
# ---------- printed hub half (print flat, skin down: no internal supports) ----------
def hub_half():
    z0=-6.9                                             # outer face; skin spans -6.9..-6.1
    s=prism(polys[0],z0,SK)
    for p in polys[1:]: s=s.cut(prism(p,z0-1,SK+2))
    add=[];cut=[]
    for k in range(4):
        for a,b in((27.5,40.),(67.5,82.)):
            m=(a+b)/2;L=b-a
            sad=cyl(BORE+1.1,L,(a,0,0),(1,0,0)).common(box(a,b,-9,9,z0,-.15))
            add.append(rz(sad,90*k))
            for sg in(1,-1):
                add.append(rz(cyl(2.6,-.15-z0,(m,sg*9.0,z0)),90*k));add.append(rz(box(m-1,m+1,min(sg*6.6,sg*9),max(sg*6.6,sg*9),z0,-.15),90*k))
                cut.append(rz(cyl(1.35,20,(m,sg*9.0,-10)),90*k))
            cut.append(rz(cyl(BORE,L+2,(a-1,0,0),(1,0,0)),90*k))
        add.append(rz(cyl(4.4,-.15-z0-3.5,(35,35,z0)),90*k));cut.append(rz(cyl(1.65,20,(35,35,-10)),90*k))
    s=fuse([s]+add)
    return s.cut(cut[0].multiFuse(cut[1:]))
# ---------- printed motor mount; slots accept M3 on any 16-25 mm bolt circle ----------
def motor_mount():
    zt=9.0;t=1.0
    p=cyl(16.,t,(0,0,zt-t)).cut(cyl(6.,t+2,(0,0,zt-t-1)))
    sl=[]
    for k in range(4):
        w=box(8.,12.5,-1.6,1.6,zt-4,zt+1).fuse([cyl(1.6,5,(8.,0,zt-4)),cyl(1.6,5,(12.5,0,zt-4))]);sl.append(rz(w,45+90*k))
        p=p.cut(rz(box(13.2,14.8,-4,4,zt-t-1,zt+1).fuse([cyl(.8,t+2,(14.,0,zt-t-1))]),90*k+0)) if k in(1,3) else p
    L0,L1=-15.,15.
    sleeve=cyl(BORE+.8,L1-L0,(L0,0,0),(1,0,0));web=box(L0,L1,-.5,.5,BORE,zt-t+.1)
    ribs=[box(-.5,.5,-13,13,BORE-3,zt-t+.1).cut(cyl(BORE,40,(-20,0,0),(1,0,0)))]
    lug=box(-13,-5,-3.2,3.2,-BORE-6.5,-BORE)
    leg=cyl(3.35,15,(8,0,-BORE-14))
    s=fuse([p,sleeve,web,lug,leg]+ribs)
    cut=[cyl(BORE,40,(-20,0,0),(1,0,0)),box(-16,-3.5,-.6,.6,-BORE-8,-BORE+1),cyl(1.35,12,(-9,-6,-BORE-3.6),(0,1,0)),cyl(2.55,13.5,(8,0,-BORE-14.1))]+sl
    cut.append(box(-3.5,-2.6,-4,4,-BORE-2,-3.5))
    return s.cut(cut[0].multiFuse(cut[1:]))
def tube(ro,ri,L,x0):return cyl(ro,L,(x0,0,0),(1,0,0)).cut(cyl(ri,L+2,(x0-1,0,0),(1,0,0)))
# ---------- rotor: lofted NACA 4-digit sections from the optimiser ----------
def section(r,c,th,m,t,te=.30,N=22):
    c=c;m/=100;t/=100;pts=[]
    def y(x):
        yc=m/.16*(.8*x-x*x) if x<.4 else m/.36*(.2+.8*x-x*x)
        yt=5*t*(.2969*math.sqrt(x)-.126*x-.3516*x*x+.2843*x**3-.1015*x**4)+(te/2/c)*x
        return yc,yt
    xs=[.5*(1-math.cos(math.pi*i/N)) for i in range(N+1)]
    up=[(x,y(x)[0]+y(x)[1]) for x in reversed(xs)];lo=[(x,y(x)[0]-y(x)[1]) for x in xs[1:]]
    a=math.radians(th)
    def P(q):
        X=(.3-q[0])*c;Z=q[1]*c;return V(r,X*math.cos(a)-Z*math.sin(a),X*math.sin(a)+Z*math.cos(a))   # LE toward +y
    bs=Part.BSplineCurve();bs.interpolate([P(q) for q in up+lo]);e=bs.toShape()
    return Part.Wire([e,Part.makeLine(P(lo[-1]),P(up[0]))])
def rotor():
    R=D/2;n=len(rot["c"]);xs=[.16+(.985-.16)*i/(n-1) for i in range(n)]
    S=[section(9.5,11.5,24.,2.,34.),section(19.,14.,23.,3.,20.)]
    for i in range(0,n,3): S.append(section(xs[i]*R,rot["c"][i],rot["th"][i],rot["m"][i],[10,8.5,7,6,5.5,5,5][min(6,int(i/3.3))]))
    S.append(section(R,rot["c"][-1]*.62,rot["th"][-1]-.4,rot["m"][-1],5.,te=.28))
    bl=Part.makeLoft(S,True,False)
    hub=cyl(11.5,5.,(0,0,-2.5));b=[rz(bl,120*k) for k in range(3)]
    s=hub.multiFuse(b)
    # 4 mm shaft bore and two M3 on 12 mm: verify against the adapter supplied with the motor
    return s.cut(cyl(2.05,20,(0,0,-10)).multiFuse([cyl(1.6,20,(6*q,0,-10)) for q in(1,-1)])),bl
# ---------- fibre spool (fixed bobbin, fibre peels off over the end) ----------
def bobbin():
    s=cyl(25,26).cut(cyl(24.2,27,(0,0,1.0)));s=s.fuse(cyl(36.5,1.0));return s.fuse(Part.makeCone(25,26,1.2,V(0,0,24.8),V(0,0,1)).cut(cyl(24.2,4,(0,0,24)))).cut(cyl(8,5,(0,0,-1)).multiFuse([cyl(1.35,5,(18*math.cos(a),18*math.sin(a),-1)) for a in(0,2.094,4.189)]))
def shroud():
    t=.7;o=cyl(40.7,32).fuse(Part.makeCone(40.7,6.7,34,V(0,0,32),V(0,0,1)));i=cyl(40,32.01,(0,0,-.01)).fuse(Part.makeCone(40,6,34.01,V(0,0,32),V(0,0,1)))
    s=o.cut(i);tor=Part.makeTorus(6.4,2.2,V(0,0,66),V(0,0,1));s=s.fuse(tor)          # rounded lip: no sharp edge on the fibre
    b=cyl(40.7,1.0,(0,0,-1)).cut(cyl(28,3,(0,0,-2)));ears=[rz(box(38,47,-5,5,-1,1.2),90*k).cut(rz(cyl(1.6,5,(43.5,0,-2)),90*k)) for k in range(4)]
    return s.multiFuse([b]+ears)
def payload_plate():                                    # 70 mm square M3 pattern + 1/4-20 clearance slot
    s=box(-39.5,39.5,-39.5,39.5,0,1.);s=s.cut(box(-32,32,-32,32,-1,3)).multiFuse([rz(box(-36,36,-4,4,0,1.),a) for a in(0,90)]+[cyl(9,1.)]+[cyl(5,1.,(35*a,35*b,0)) for a in(1,-1) for b in(1,-1)])
    s=s.cut(cyl(3.3,5,(0,0,-1)).multiFuse([cyl(1.65,5,(35*a,35*b,-1)) for a in(1,-1) for b in(1,-1)]+[cyl(1.35,5,(25*a,0,-1)) for a in(1,-1)]+[cyl(1.35,5,(0,25*a,-1)) for a in(1,-1)]))
    return s
