"""Detailed models of bought-in parts. Each returns [(shape, material), ...] in its own frame (mm)."""
import FreeCAD as App,Part,math,random
V=App.Vector;FD="/usr/share/fonts/truetype/dejavu/";FN="DejaVuSans-Bold.ttf"
def cyl(r,h,p=(0,0,0),d=(0,0,1)):return Part.makeCylinder(r,h,V(*p),V(*d))
def cone(a,b,h,p=(0,0,0),d=(0,0,1)):return Part.makeCone(a,b,h,V(*p),V(*d))
def cb(cx,cy,z,w,l,h):return Part.makeBox(w,l,h,V(cx-w/2,cy-l/2,z))
def box(x0,x1,y0,y1,z0,z1):return Part.makeBox(x1-x0,y1-y0,z1-z0,V(x0,y0,z0))
def rb(cx,cy,z,w,l,h,r):
    b=cb(cx,cy,z,w,l,h);return b.makeFillet(r,[e for e in b.Edges if abs(e.tangentAt(e.FirstParameter).z)>.9])
def P(x=0,y=0,z=0,ax=(0,0,1),an=0):return App.Placement(V(x,y,z),App.Rotation(V(*ax),an))
def mv(items,*pl):
    o=[]
    for s,m in items:
        s=s.copy()
        for p in pl:s=s.transformed(p.toMatrix(),True)
        o.append((s,m))
    return o
def text(t,size,x,y,z,an=0,th=.04,mat="silk",center=True):
    f=[]
    for ch in Part.makeWireString(t,FD,FN,size,0):
        if ch:f.append(Part.makeFace(ch,"Part::FaceMakerBullseye").extrude(V(0,0,th)))
    c=Part.makeCompound(f);b=c.BoundBox
    c.translate(V(-b.Center.x,-b.Center.y,0) if center else V(0,0,0));c.rotate(V(0,0,0),V(0,0,1),an);c.translate(V(x,y,z));return [(c,mat)]
class Tube:
    """A round wire along a smooth curve: exact solid on demand, light mesh for display."""
    def __init__(s,pts,r):s.pts=[V(*p) for p in pts];s.r=r
    def copy(s):return s
    def transformed(s,m,*_):return Tube([tuple(m.multVec(p)) for p in s.pts],s.r)
    def edge(s):b=Part.BSplineCurve();b.interpolate(s.pts);return b.toShape()
    def solid(s):
        e=s.edge();c=Part.Wire([Part.makeCircle(s.r,e.valueAt(e.FirstParameter),e.tangentAt(e.FirstParameter))]);return Part.Wire([e]).makePipeShell([c],True,True)
    def tessellate(s,_=0,K=12):
        e=s.edge();N=max(24,int(e.Length/1.2));N=min(N,260);a,b=e.FirstParameter,e.LastParameter;vs,fs=[],[];n=None
        for i in range(N+1):
            t=a+(b-a)*i/N;p=e.valueAt(t);d=e.tangentAt(t);d=d.normalize()
            if n is None:n=d.cross(V(.31,.52,.79)).normalize()
            n=(n-d*n.dot(d)).normalize();q=d.cross(n)
            vs+=[p+n*(s.r*math.cos(2*math.pi*k/K))+q*(s.r*math.sin(2*math.pi*k/K)) for k in range(K)]
            if i:o=(i-1)*K;fs+=[f for k in range(K) for f in((o+k,o+(k+1)%K,o+K+k),(o+(k+1)%K,o+K+(k+1)%K,o+K+k))]
        for o,fl in((0,1),(N*K,0)):fs+=[(o,o+k+1,o+k) if fl else (o,o+k,o+k+1) for k in range(1,K-1)]
        return vs,fs
    class _B:DiagonalLength=100.
    BoundBox=_B
def real(s):return s.solid() if isinstance(s,Tube) else s
def tube_path(pts,r,mat):t=Tube(pts,r);return [(t,mat)],t.edge()
def min_radius(e,n=400):
    a,b=e.FirstParameter,e.LastParameter;return min(1/max(e.curvatureAt(a+(b-a)*i/n),1e-9) for i in range(1,n))
def screw(r=1.5,h=6,p=(0,0,0),d=(0,0,1)):      # socket cap, head sitting at p, shank along -d
    D=V(*d);q=V(*p);hd=cyl(r*1.85,r*1.9,p,d);hx=Part.makePolygon([V(r*math.cos(i*math.pi/3),r*math.sin(i*math.pi/3),0) for i in range(7)])
    hx=Part.Face(hx).extrude(V(0,0,r*1.3));hx.Placement=App.Placement(q+D*(r*.7),App.Rotation(V(0,0,1),D));return [(hd.cut(hx),"steel_black"),(cyl(r,h,p,(-D.x,-D.y,-D.z)),"steel")]
def chip(x,y,z,w,l,h=1.,label=None,pins=0,pitch=.5,mat="ic",sz=None):
    o=[(cb(x,y,z+.08,w,l,h),mat),(cyl(.25,.02,(x-w/2+.7,y+l/2-.7,z+h+.07)),"silk")];L=[]
    for k in range(pins):
        q=(k-(pins-1)/2)*pitch
        for s in(1,-1):
            L+=[cb(x+q,y+s*(l/2+.35),z,.22,.9,.18),cb(x+s*(w/2+.35),y+q,z,.9,.22,.18)]
    if L:o.append((Part.makeCompound(L),"tin"))
    if label:o+=text(label,sz or min(w/ max(3,len(label))*1.25,l*.3),x,y,z+h+.085,mat="laser")
    return o
def rc(x,y,z,kind="C",rot=0,s=1.):
    l,w,h=1.6*s,.8*s,(.7 if kind=="C" else .4)*s;b={"C":"cap_tan","R":"ic","L":"ferrite"}[kind]
    it=[(cb(0,0,0,l*.56,w,h),b),(Part.makeCompound([cb(q*l*.39,0,0,l*.22,w,h*1.02) for q in(1,-1)]),"tin")]
    return mv(it,P(x,y,z,an=rot))
def scatter(z,rect,keep,n,seed):
    """seeded rows of 0402/0603 passives avoiding keep-out rectangles"""
    R=random.Random(seed);o=[];occ=list(keep);x0,x1,y0,y1=rect;t=0
    while n and t<4000:
        t+=1;rot=R.choice((0,90));x,y=round(R.uniform(x0,x1)*2)/2,round(R.uniform(y0,y1)*2)/2;a,b=(1.1,.7) if rot==0 else (.7,1.1)
        if any(x+a>k[0] and x-a<k[1] and y+b>k[2] and y-b<k[3] for k in occ):continue
        occ.append((x-a,x+a,y-b,y+b));o+=rc(x,y,z,R.choice("CCCRRL"),rot,.72 if R.random()<.6 else .95);n-=1
    return o
def board(w,l,t,holes,hr,mat="pcb_black",r=2.):
    b=rb(0,0,0,w,l,t,r);o=[]
    for h in holes:b=b.cut(cyl(hr,t+2,(h[0],h[1],-1)))
    if holes:o.append((Part.makeCompound([cyl(hr+1.0,t+.06,(h[0],h[1],-.03)).cut(cyl(hr,t+2,(h[0],h[1],-1))) for h in holes]),"gold"))
    return [(b,mat)]+o
def gh(n,mat="conn_white"):                     # JST-GH horizontal socket, opening toward +y, origin at mouth centre
    w=1.25*(n-1)+4.4;b=box(-w/2,w/2,-4.2,0,0,4.0).cut(box(-w/2+.7,w/2-.7,-3.2,1,.7,3.3))
    return [(b,mat),(Part.makeCompound([cb((i-(n-1)/2)*1.25,-3.2,1.7,.3,5,.3) for i in range(n)]),"gold")]
def gh_plug(n):
    w=1.25*(n-1)+2.9;return [(box(-w/2,w/2,-2.8,2.2,.8,3.2),"conn_white"),(box(-1.2,1.2,-1,2.6,3.2,3.9),"conn_white")]
def usbc(mat="steel"):
    b=box(-4.5,4.5,-7.3,0,0,3.2);b=b.makeFillet(1.45,[e for e in b.Edges if abs(e.tangentAt(e.FirstParameter).y)>.9]);i=box(-4.15,4.15,-6,1,.35,2.85);i=i.makeFillet(1.2,[e for e in i.Edges if abs(e.tangentAt(e.FirstParameter).y)>.9]);return [(b.cut(i),mat),(box(-3.3,3.3,-5.5,-.7,1.25,1.95),"ic")]
# ---------------- propulsion ----------------
def motor():
    o=[];b=cyl(17.5,2.2).cut(cyl(5.2,4,(0,0,-1)))
    for k in range(6):
        a=math.radians(60*k+30);b=b.cut(cyl(3.4,5,(11.4*math.cos(a),11.4*math.sin(a),-1)))
    o+=[(b,"anod_black"),(cyl(6.2,10,(0,0,1)).cut(cyl(3,12,(0,0,0))),"anod_black"),(cyl(2,19.5,(0,0,-1)),"steel")]
    iron=cyl(11.6,5.2,(0,0,4.2)).cut(cyl(6.2,8,(0,0,3)));T=[];W=[]
    for k in range(18):
        R=P(an=20*k).toMatrix();T.append(box(11,18.6,-.9,.9,4.2,9.4).fuse(box(18,19.3,-2.6,2.6,4.2,9.4)).transformed(R))
        for j in range(4):
            c=rb(0,0,0,3.0+.28*j,7.0+.5*j,1.0,.9);c=cb(0,0,0,1.0,4.6+.25*j,7.0+.2*j);c=c.makeFillet(.45,[e for e in c.Edges if abs(e.tangentAt(e.FirstParameter).y)>.9]);c.translate(V(13.0+1.35*j,0,3.3-.1*j));W.append(c.transformed(R))
    o+=[(iron,"steel_dark"),(Part.makeCompound(T),"steel_dark"),(Part.makeCompound(W),"copper")]
    bell=cyl(22.17,11.2,(0,0,3.2)).cut(cyl(21.0,20,(0,0,0)));mg=[cb(20.35,0,3.6,1.2,4.5,8.6).transformed(P(an=15*k).toMatrix()) for k in range(24)]
    cap=cone(22.17,19.6,1.8,(0,0,14.4)).fuse(cyl(19.6,.8,(0,0,16.2))).cut(cyl(20.2,1.7,(0,0,14.3)))
    for k in range(9):
        s=box(8.2,17.6,-2.3,2.3,10,20);s=s.makeFillet(2.0,[e for e in s.Edges if abs(e.tangentAt(e.FirstParameter).z)>.9]);s.rotate(V(0,0,0),V(0,0,1),40*k);cap=cap.cut(s)
    o+=[(bell,"anod_black"),(Part.makeCompound(mg),"steel"),(cap.fuse(cyl(7.4,5,(0,0,12))).cut(cyl(2.02,30)),"anod_black"),(cyl(22.25,.7,(0,0,12.2)).cut(cyl(22.1,2,(0,0,12))),"accent")]
    ring=[]
    for k in range(6):ring+=[]
    o+=text("KV400",2.2,0,-5.2,17.0,mat="silk",th=.05);return o
def prop_clamp():
    w=cyl(8.5,1.4,(0,0,2.5)).cut(cyl(2.1,4,(0,0,2)));return [(w,"alu")]+screw(1.5,8,(6,0,3.9))+screw(1.5,8,(-6,0,3.9))+[(cyl(3.9,3.4,(0,0,3.9)),"steel")]
def foot():
    f=cyl(3.9,16,(0,0,2)).fuse(Part.makeSphere(6.2,V(0,0,3.2))).cut(cyl(2.55,30,(0,0,3)));return [(f.cut(box(-9,9,-9,9,-9,-1.4)),"tpu")]
# ---------------- electronics ----------------
H305=[(a*15.25,b*15.25) for a in(1,-1) for b in(1,-1)]
def esc():
    o=board(37,37,1.6,H305,2.0,"pcb_black",3.);k=[(a*15.25-4,a*15.25+4,b*15.25-4,b*15.25+4) for a in(1,-1) for b in(1,-1)]
    for i in range(4):
        for j in range(3):
            x,y=(-9+6*i,-7+7*j);o+=chip(x,y,1.6,5,6,1.,"30H10",mat="ic",sz=.85);o.append((cb(x,y+3.1,1.6,4.2,.7,.25),"tin"));k.append((x-2.9,x+2.9,y-3.9,y+3.9))
            o.append((cb(x,y,-1.0,5,6,1.),"ic"))
    pads=[];bl=[]
    for s in(1,-1):
        for g in(1,-1):
            for q in range(3):
                x=g*(3.2+3.1*q);y=s*16.6;pads.append(cb(x,y,1.58,2.2,2.6,.06));m=Part.makeSphere(1.25,V(x,y,1.5)).common(cb(x,y,1.6,4,4,3));bl.append(m)
    o+=[(Part.makeCompound(pads),"gold"),(Part.makeCompound(bl),"solder")];bt=[cb(x,0,1.58,4.2,3.4,.06) for x in(16,)]
    o+=text("4in1 ESC 35A",1.5,0,12.6,1.61);return o
def fc():
    o=board(36,36,1.6,H305,2.0,"pcb_black",3.);z=1.6
    o+=chip(0,0,z,14,14,1.4,"STM32H743",pins=25,pitch=.5,sz=1.45)+chip(-11.,0.5,z,3,2.5,.9,"ICM",sz=.7)+chip(-11,-4.5,z,3,2.5,.9,"BMI",sz=.7)+chip(11.5,5.5,z,2.5,2.0,.8,mat="steel")+chip(11.5,-.5,z,5,6,.8,"W25N",sz=.8)+[(cb(11,-6.8,z,3.2,2.5,.8),"steel")]
    for x,y,a,n in((0,17.2,0,8),(0,-17.2,180,8)):o+=mv(gh(6 if n>7 else 4),P(x-5.5,y,z,an=a))+mv(gh(4),P(x+6.,y,z,an=a))
    o+=mv(usbc(),P(17.8,0,z,an=-90))
    o+=scatter(z,(-15,13.6,-12,12),[(-9,9,-9,9),(-13,-9,-7,3),(9.5,18,-9,8),(-18,-11,10,18),(-18,-11,-18,-10),(11,18,10,18),(11,18,-18,-10)],46,3)
    o+=[(cb(8.6,10.2,z,1.2,.8,.5),"led_blue"),(cb(10.6,10.2,z,1.2,.8,.5),"led_green")]+text("H743 FC",1.5,-3,10.6,z+.01)
    tri=Part.Face(Part.makePolygon([V(-13.6,8.2,z),V(-11.6,8.2,z),V(-12.6,10.2,z),V(-13.6,8.2,z)])).extrude(V(0,0,.04));return o+[(tri,"silk")]
def sbc():                                       # 65 x 30 single-board computer, RJ45 removed and wired
    H=[(a*29,b*11.5) for a in(1,-1) for b in(1,-1)];o=board(65,30,1.4,H,1.35,"pcb_black",3.);z=1.4
    o+=chip(-6,-1,z,15.5,15.5,.9);hs=cb(-6,-1,z+1.,15,15,1.2);fins=[cb(-6-6.6+2.2*i,-1,z+2.2,.8,15,4.2) for i in range(7)];o+=[(hs,"alu"),(Part.makeCompound(fins),"alu")]
    o+=chip(11.5,1.5,z,10,14.5,.9,"LPDDR4",sz=1.25)+chip(-21.5,2.,z,8,8,.9,"RK817",pins=12,pitch=.5,sz=1.1)
    pins=[cyl(.85,.05,(-24.13+2.54*i,13.0-2.3*j,z)).cut(cyl(.48,2,(-24.13+2.54*i,13.0-2.3*j,z-1))) for i in range(20) for j in(0,1)];o.append((Part.makeCompound(pins),"gold"))
    o+=mv(usbc(),P(4,-15.6,z,an=180))+mv(usbc(),P(17,-15.6,z,an=180));o.append((box(-15.5,-8.5,-15.6,-9.5,z,z+2.9),"steel"))
    o+=[(box(25.5,31,-8.3,8.3,z,z+1.2),"conn_white"),(box(29.6,31.6,-8.5,8.5,z,z+1.5),"ic"),(box(-32.9,-21,-15,-4.5+0,-1.5,-.02),"steel")]
    o+=scatter(z,(-31,24,-9,9),[(-15,3,-10,8),(5.5,17.5,-6.5,9.5),(-27,-16,-4,7),(0,22,-16,-7.5),(-17,-7,-16,-9)],34,8)
    return o+text("ZERO 3E",1.9,20.6,-5.6,z+.01,90)
def sfp(lc=True):
    """SFP cage + BiDi single-fibre module. Origin: cage rear-bottom centre; fibre port faces +x."""
    c=box(0,46.5,-7.25,7.25,0,9.7).cut(box(-1,50,-6.95,6.95,.3,9.4)).fuse(box(0,.3,-7.25,7.25,0,9.7));v=[cyl(1.1,2,(8+4.6*i,-3.5+3.5*j,8.6)) for i in range(7) for j in range(3)];c=c.cut(v[0].multiFuse(v[1:]))
    spr=[box(43.5,46.9,-6.2+2.55*i,-4.3+2.55*i,9.7,10.05) for i in range(5)]+[box(43.5,46.9,s*7.25-(.35 if s<0 else 0),s*7.25+(.35 if s>0 else 0),1.3+2.6*i,3.1+2.6*i) for s in(1,-1) for i in range(3)]
    m=box(4,58,-6.7,6.7,.6,9.0);nose=box(47.2,58,-7.0,7.0,.4,9.9)
    port=box(44.6,60,-2.9,2.9,1.9,7.6).fuse(box(46,60,-2.35,2.35,7.,8.7));m=m.fuse(nose).cut(port);sl=cyl(1.25,8.2,(44.6,0,4.7),(1,0,0)).cut(cyl(.65,10,(44,0,4.7),(1,0,0)))
    bale=box(54.5,57,-7.9,7.9,.9,2.1).fuse(box(54.5,61.5,-7.9,-7.1,.9,2.1)).fuse(box(54.5,61.5,7.1,7.9,.9,2.1)).fuse(box(60.3,61.5,-7.9,7.9,.9,2.1)).cut(box(54,58.2,-7.05,7.05,0,3))
    o=[(c,"steel"),(Part.makeCompound(spr),"steel"),(m,"alu"),(sl,"ceramic"),(bale,"latch_blue")];lab=box(12,42,-5.6,5.6,9.72,9.76);return o+[(lab,"label")]+text("1.25G BiDi SM LC 1310/1550",1.45,27,-2.2,9.77,180,mat="ink")+text("< FIBRE PORT",2.4,27,1.9,9.77,180,mat="ink")
def lc_plug():
    """LC/UPC simplex plug (blue = single-mode), ferrule tip at origin pointing -x; cable leaves toward +x."""
    b=box(1.8,15,-2.25,2.25,-2.25,2.25);b=b.cut(cyl(1.6,8,(1,0,0),(1,0,0)));t=box(4.5,16,-1.1,1.1,2.25,3.1).fuse(box(10.5,16.5,-1.6,1.6,2.9,3.7));lat=box(5.2,7,-2.1,2.1,2.25,3.6)
    bk=box(15,21,-2.9,2.9,-2.9,3.1);tr=box(15.2,20.,-1.5,1.5,3.1,4.3)
    bt=cone(2.5,1.0,13,(21,0,0),(1,0,0)).cut(cyl(.5,20,(20,0,0),(1,0,0)))
    for i in range(5):bt=bt.cut(cyl(4,.55,(22.8+2.1*i,0,0),(1,0,0)).cut(cyl(1.55-.16*i,.6,(22.8+2.1*i,0,0),(1,0,0))))
    return [(cyl(.625,8,(0,0,0),(1,0,0)),"ceramic"),(b.fuse(t).fuse(lat),"lc_blue"),(bk.fuse(tr),"lc_blue"),(bt,"boot_white")]
def converter():
    """46 x 32 media-converter board; SFP port overhangs the +x edge. Origin board centre, z=0 underside."""
    H=[(a*20,b*13.2) for a in(1,-1) for b in(1,-1)];o=board(46,32,1.6,H,1.1,"pcb_green",2.);z=1.6
    o+=mv(sfp(),P(-16.5,-3.,z));o+=[(box(-22,-17.3,-9,3,z,z+.9),"ic")]
    o+=mv(gh(2),P(-12,16.3,z))+mv(gh(4),P(-1.,16.3,z));o+=chip(-10.5,8.3,z,5,5,.9,"PHY",pins=8,pitch=.5,sz=1.2)+[(cb(-2.,8.2,z,6.5,4.6,3.2),"ic"),(cb(5.5,8.3,z,3.2,2.5,.8),"steel")]
    for i,c in enumerate(("led_green","led_green","led_amber")):o.append((cb(10.5+3*i,8.6,z,1.6,.9,.6),c))
    o+=text("PWR",.9,10.5,7.2,z+.01)+text("LINK",.9,13.6,7.2,z+.01)+text("FIBRE",.9,16.9,7.2,z+.01)+text("5V IN",1.15,-12,11.3,z+.01)+text("ETH",1.15,-1,11.3,z+.01)
    o+=scatter(z,(-21,20,5,13),[(-15,-6,4,20),(-6.5,8,4,20),(8.5,19,6,10.5),(16,24,9,17),(-24,-16,9,17)],12,5);return o
def battery():
    o=[];cells=[];caps=[]
    for y in(-10.85,10.85):
        for z in(10.85,32.55):cells.append(cyl(10.6,70,(-35,y,z),(1,0,0)));caps.append(cyl(7.5,.6,(35,y,z),(1,0,0)))
    w=box(-36,36,-21.9,21.9,0,43.4);w=w.makeFillet(9.5,[e for e in w.Edges if abs(e.tangentAt(e.FirstParameter).x)>.9]);i=box(-40,40,-21.6,21.6,.3,43.1);i=i.makeFillet(9.3,[e for e in i.Edges if abs(e.tangentAt(e.FirstParameter).x)>.9])
    o+=[(Part.makeCompound(cells),"cell"),(w.cut(i),"wrap_blue")];n=[box(s*35.6-.1,s*35.6+.1,-14,14,z-3,z+3) for s in(1,-1) for z in(10.85,32.55)];o.append((Part.makeCompound(n),"tin"))
    o+=mv(text("4S1P  14.4 V  72 Wh",4.2,0,0,0,mat="silk"),P(0,-21.92,24,(1,0,0),90))+mv(text("21700 P50B",3.2,0,0,0,mat="silk"),P(0,-21.92,16,(1,0,0),90))+text("CAVEWREN PACK",4.2,0,0,43.42)
    return o
def xt30():
    a=box(0,11,-5.1,5.1,-2.6,2.6);a=a.makeFillet(1.,[e for e in a.Edges if abs(e.tangentAt(e.FirstParameter).x)>.9]);b=box(11.2,21,-5.1,5.1,-2.6,2.6);b=b.makeFillet(1.,[e for e in b.Edges if abs(e.tangentAt(e.FirstParameter).x)>.9]);return [(a.fuse(b),"xt_yellow")]
def flow():
    b=rb(0,0,-15,16.5,29,15,1.5);return [(b,"nylon"),(cyl(3.6,1.4,(0,8,-16.2)),"ic"),(cyl(2.4,1.0,(0,8,-16.6)),"lens"),(box(-5,5,-10,0,-15.3,-15),"ir_window")]+mv(text("FLOW+LASER",1.6,0,0,0),P(8.27,0,-7,(0,1,0),90),)
def gps():
    b=rb(0,0,0,22,22,5.5,5);b=b.makeFillet(1.4,[e for e in b.Edges if e.BoundBox.ZMin>5.4]);return [(b,"nylon"),(cb(0,0,5.45,14,14,.1),"ceramic")]+text("GNSS",2.4,0,0,5.58,mat="ink")
# ---------------- cameras ----------------
def m12(d,L,f,coat):                             # lens barrel along +x, origin = sensor board front
    o=[(box(0,7,-7,7,-7,7).fuse(box(0,2.5,-10,10,-3,3)),"nylon"),(cyl(6,L-5,(5,0,0),(1,0,0)).cut(cyl(f/2,L,(8,0,0),(1,0,0))),"anod_black")]
    k=[cyl(6.25,.35,(8+.9*i,0,0),(1,0,0)).cut(cyl(5.9,.6,(7.9+.9*i,0,0),(1,0,0))) for i in range(4)];o.append((Part.makeCompound(k),"anod_black"))
    h=cyl(d/2,5,(L-4,0,0),(1,0,0)).cut(cone(f/2,f/2+1.2,4.2,(L-3,0,0),(1,0,0)));s=Part.makeSphere(f*.9,V(L-.6-f*.9,0,0)).common(cyl(f/2+.1,8,(L-7,0,0),(1,0,0)));return o+[(h,"anod_black"),(s,coat)]
def camera_ball():
    """Sealed pod, pitch axis = y, looking along +x. IR (850 nm) left, night-vision right, thermal centre."""
    o=[];W=42.;R=33.
    def body(r,w,f):
        pr=[V(0,-w,0),V(0,-w,r-f)];e=[Part.makeLine(V(0,-w,0),V(0,-w,r-f)),Part.Arc(V(0,-w,r-f),V(0,-w+f*(1-math.cos(math.pi/4)),r-f+f*math.sin(math.pi/4)),V(0,-w+f,r)).toShape(),Part.makeLine(V(0,-w+f,r),V(0,w-f,r)),Part.Arc(V(0,w-f,r),V(0,w-f*(1-math.cos(math.pi/4)),r-f+f*math.sin(math.pi/4)),V(0,w,r-f)).toShape(),Part.makeLine(V(0,w,r-f),V(0,w,0)),Part.makeLine(V(0,w,0),V(0,-w,0))]
        return Part.Face(Part.Wire(e)).revolve(V(0,0,0),V(0,1,0),360)
    s=body(R,W,13).cut(body(R-1.2,W-1.2,12));fx=27.5;s=s.cut(box(fx,60,-60,60,-60,60));holes=[((fx-6,23.,-3),11.6),((fx-6,-23.,-3),15.2),((fx-6,0,8.),9.2)]
    fp=body(R-1.3,W-1.3,12).common(box(fx-1.6,fx,-60,60,-60,60))
    for p,r in holes:fp=fp.cut(cyl(r,12,p,(1,0,0)))
    seam=None
    gr=body(R+1,W+1,13).cut(body(R-.45,W-.45,12.7));s=s.cut(gr.common(box(6,6.5,-60,60,-60,60)))
    o+=[(s,"nylon"),(fp,"faceplate")]
    # night vision: IMX462 starlight, 24 x 25 board, M12
    o+=mv(board(24,25,1.2,[(a*10.5,b*10.5) for a in(1,-1) for b in(1,-1)],1.1,"pcb_black",1.5),P(0,0,0,(0,1,0),90),P(3.6,23,-3))+mv(m12(17,23,13.5,"lens_nv"),P(4.8,23,-3))
    o.append((cyl(11.5,1.6,(fx-2.4,23,-3),(1,0,0)).cut(cyl(8.9,5,(fx-4,23,-3),(1,0,0))),"accent_teal"))
    # active infrared: IMX462 without IR-cut, 850 nm band-pass, ring of eight 850 nm LEDs
    o+=mv(board(26,26,1.2,[(a*11,b*11) for a in(1,-1) for b in(1,-1)],1.1,"pcb_black",1.5),P(0,0,0,(0,1,0),90),P(3.6,-23,-3))+mv(m12(14,23,10.5,"lens_ir"),P(4.8,-23,-3))
    ring=cyl(15.,1.,(fx-4.5,-23,-3),(1,0,0)).cut(cyl(7.4,5,(fx-6,-23,-3),(1,0,0)));o.append((ring,"pcb_black"));o.append((cyl(15.1,1.2,(fx-1.4,-23,-3),(1,0,0)).cut(cyl(14.,5,(fx-3,-23,-3),(1,0,0))),"accent_red"))
    for k in range(8):
        a=math.radians(45*k+22.5);y,z=-23+10.9*math.cos(a),-3+10.9*math.sin(a);o+=[(box(fx-3.5,fx-2.7,y-1.7,y+1.7,z-1.7,z+1.7),"conn_white"),(Part.makeSphere(1.5,V(fx-2.7,y,z)).common(box(fx-2.7,fx,y-3,y+3,z-3,z+3)),"led_ir"),(box(fx-2.75,fx-2.65,y-.5,y+.5,z-.5,z+.5),"gold")]
    # thermal: 21 x 21 mm, 256 x 192 LWIR core with 9 mm germanium lens
    o+=[(box(2,13,-10.5,10.5,-2.5,18.5),"alu"),(cyl(8.4,13,(13,0,8),(1,0,0)).cut(cyl(6.9,20,(16,0,8),(1,0,0))),"anod_black"),(cyl(9.1,1.6,(fx-2.,0,8),(1,0,0)).cut(cyl(7.4,5,(fx-4,0,8),(1,0,0))),"accent")]
    o.append((Part.makeSphere(13,V(fx-15.,0,8)).common(cyl(7.,10,(fx-8,0,8),(1,0,0))),"germanium"))
    Q=App.Placement(V(fx+.02,0,0),App.Rotation(V(0,1,0),V(0,0,1),V(1,0,0),"ZXY"))
    def lab(t,y,z,c="silk",sz=2.0):return [(s.transformed(Q.toMatrix(),True),m) for s,m in text(t,sz,y,z,0,mat=c)]
    o+=lab("THERMAL",0,-4.2)+lab("NIGHT",23,11.2)+lab("IR 850",-26,14.3)
    for y,z in((0,-10.5),(8,-15.5),(-3.5,-15.5),(37,-3),(12.5,14),(-12.5,14)):o+=screw(.9,3,(fx,y,z),(1,0,0))
    o+=[(Part.makeCompound([box(-26,-14,-20+5*i,-18.4+5*i,-40,40).common(body(R+.3,W,13)).cut(body(R-.2,W-.2,12.8)) for i in range(9)]),"ic")]
    return o
def gimbal_motor(r=14.,h=13.):                   # axis z; its screws are hidden inside the yoke
    o=[(cyl(r,h*.55),"anod_black"),(cyl(r,h*.38,(0,0,h*.62)),"anod_black"),(cyl(r-.8,h),"steel_dark"),(cyl(r+.06,.6,(0,0,h*.3)).cut(cyl(r-.1,2,(0,0,h*.25))),"accent")]
    return o
