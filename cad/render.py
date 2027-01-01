"""Photoreal renders with Blender Cycles.  python3 render.py <mesh.pkl> <shot> [samples] [scale]"""
import os;ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));BUILD=ROOT+"/cad/build";os.makedirs(BUILD,exist_ok=True)
import bpy,pickle,sys,math,numpy as np,mathutils,json
from bpy_extras.object_utils import world_to_camera_view
PK,SHOT=sys.argv[1],sys.argv[2];SMP=int(sys.argv[3]) if len(sys.argv)>3 else 96;SC=float(sys.argv[4]) if len(sys.argv)>4 else 1.;OUT=ROOT+"/figures/"
bpy.ops.wm.read_factory_settings(use_empty=True);sc=bpy.context.scene
M={ # name: (rgb, metallic, roughness, extras)
 "alu_print":((.56,.57,.59),1,.44,{"noise":(900,.10)}),"alu":((.72,.73,.75),1,.28,{}),"anod_black":((.018,.019,.022),.85,.34,{}),"steel":((.62,.62,.63),1,.24,{}),"steel_dark":((.20,.20,.21),1,.42,{}),"steel_black":((.03,.03,.03),.9,.35,{}),
 "carbon":((.016,.017,.019),0,.30,{"coat":.6,"weave":1}),"carbon_gloss":((.016,.017,.019),0,.36,{"coat":.35,"weave":1}),"nylon":((.022,.023,.025),0,.62,{"noise":(1400,.06)}),"nylon_white":((.72,.72,.70),0,.5,{}),"shell":((.030,.036,.043),0,.38,{"coat":.35,"noise":(2200,.03)}),"faceplate":((.008,.008,.010),0,.38,{"coat":.15}),
 "accent":((.90,.19,.02),0,.36,{}),"accent_teal":((.0,.42,.45),.6,.3,{}),"accent_red":((.55,.02,.02),.6,.3,{}),"pcb_black":((.010,.011,.013),0,.30,{"coat":.5}),"pcb_green":((.004,.085,.035),0,.28,{"coat":.6}),"gold":((.95,.66,.22),1,.22,{}),"tin":((.74,.74,.74),1,.3,{}),"solder":((.70,.71,.73),1,.16,{}),
 "ic":((.014,.014,.015),0,.5,{}),"laser":((.34,.35,.36),0,.6,{}),"silk":((.86,.87,.87),0,.5,{}),"ink":((.03,.03,.04),0,.6,{}),"label":((.86,.86,.83),0,.45,{}),"cap_tan":((.42,.27,.15),0,.4,{}),"ferrite":((.10,.10,.11),0,.55,{}),"conn_white":((.80,.79,.74),0,.42,{}),"copper":((.80,.30,.10),1,.26,{}),
 "ceramic":((.88,.87,.83),0,.2,{}),"cell":((.12,.35,.20),.1,.35,{}),"wrap_blue":((.012,.065,.19),0,.24,{"coat":.5}),"xt_yellow":((.92,.58,.02),0,.35,{}),"lc_blue":((.01,.13,.62),0,.28,{}),"latch_blue":((.02,.20,.70),0,.35,{}),"boot_white":((.85,.85,.85),0,.5,{}),
 "fibre_yellow":((.95,.62,.01),0,.32,{}),"fibre_wound":((.80,.84,.86),0,.16,{"wound":1,"coat":.8}),"fibre_raw":((.9,.95,1.),0,.08,{"emit":((.75,.9,1.),.25)}),"splice":((.9,.9,.92),0,.08,{"alpha":.55}),"clear":((.97,.985,1.),0,.03,{"alpha":.13,"coat":1}),
 "rubber":((.016,.016,.016),0,.75,{}),"tpu":((.90,.19,.02),0,.5,{}),"fpc":((.72,.30,.03),0,.3,{}),"ir_window":((.05,.0,.01),0,.08,{"coat":1}),"lens":((.01,.01,.03),.1,.03,{"coat":1}),
 "germanium":((.55,.22,.09),.85,.07,{"coat":1}),"lens_nv":((.01,.12,.10),.35,.03,{"coat":1,"irid":(.1,.75,.55)}),"lens_ir":((.16,.004,.02),.35,.03,{"coat":1}),"led_ir":((.85,.80,.85),0,.05,{"alpha":.5,"coat":1}),
 "led_green":((.02,.9,.2),0,.3,{"emit":((.03,1,.22),6)}),"led_blue":((.05,.2,1),0,.3,{"emit":((.05,.25,1),6)}),"led_red":((1,.03,.02),0,.3,{"emit":((1,.02,.01),7)}),"led_amber":((1,.45,.02),0,.3,{"emit":((1,.4,.02),5)}),"led_white":((1,1,1),0,.3,{"emit":((.85,.93,1),5)}),
 "wire_red":((.62,.012,.01),0,.42,{}),"wire_black":((.015,.015,.015),0,.45,{}),"wire_yellow":((.85,.55,.02),0,.42,{}),"wire_green":((.02,.33,.07),0,.42,{}),"wire_white":((.78,.78,.76),0,.42,{}),"wire_grey":((.30,.31,.32),0,.42,{}),"wire_orange":((.85,.24,.02),0,.42,{})}
def mat(n):
    if n in bpy.data.materials:return bpy.data.materials[n]
    c,me,ro,x=M[n];m=bpy.data.materials.new(n);m.use_nodes=True;T=m.node_tree;b=T.nodes.get("Principled BSDF");I=b.inputs;I["Base Color"].default_value=(*c,1);I["Metallic"].default_value=me;I["Roughness"].default_value=ro
    if "coat" in x:I["Coat Weight"].default_value=x["coat"];I["Coat Roughness"].default_value=.06
    if "glass" in x:I["Transmission Weight"].default_value=x["glass"];I["IOR"].default_value=1.08 if "thin" in x else 1.45
    if "alpha" in x:I["Alpha"].default_value=x["alpha"]
    if "emit" in x:I["Emission Color"].default_value=(*x["emit"][0],1);I["Emission Strength"].default_value=x["emit"][1]
    N=T.nodes;L=T.links;tc=N.new("ShaderNodeTexCoord")
    if "noise" in x:
        t=N.new("ShaderNodeTexNoise");t.inputs["Scale"].default_value=x["noise"][0]/1000;t.inputs["Detail"].default_value=3;bp=N.new("ShaderNodeBump");bp.inputs["Strength"].default_value=x["noise"][1];bp.inputs["Distance"].default_value=.3;L.new(tc.outputs["Object"],t.inputs["Vector"]);L.new(t.outputs[0],bp.inputs["Height"]);L.new(bp.outputs[0],I["Normal"])
    if "weave" in x:                                   # 2x2 twill look from two crossed waves
        w=N.new("ShaderNodeTexChecker");w.inputs["Scale"].default_value=.55;w.inputs["Color1"].default_value=(*[q*.8 for q in c],1);w.inputs["Color2"].default_value=(*[q*1.5 for q in c],1);mp=N.new("ShaderNodeMapping");mp.inputs["Rotation"].default_value=(0,0,.785);L.new(tc.outputs["Object"],mp.inputs["Vector"]);L.new(mp.outputs[0],w.inputs["Vector"]);L.new(w.outputs[0],I["Base Color"])
    if "wound" in x:
        mp=N.new("ShaderNodeMapping");mp.inputs["Rotation"].default_value=(0,math.radians(12),0);w=N.new("ShaderNodeTexWave");w.bands_direction="X";w.inputs["Scale"].default_value=.62;w.inputs["Distortion"].default_value=.25;r=N.new("ShaderNodeValToRGB");r.color_ramp.elements[0].color=(.42,.47,.50,1);r.color_ramp.elements[1].color=(.93,.96,.98,1);bp=N.new("ShaderNodeBump");bp.inputs["Strength"].default_value=.7;bp.inputs["Distance"].default_value=.3
        L.new(tc.outputs["Object"],mp.inputs["Vector"]);L.new(mp.outputs[0],w.inputs["Vector"]);L.new(w.outputs[0],r.inputs[0]);L.new(r.outputs[0],I["Base Color"]);L.new(w.outputs[0],bp.inputs["Height"]);L.new(bp.outputs[0],I["Normal"])
    return m
A=pickle.load(open(PK,"rb"))
S=dict( # camera position, target, lens mm, hidden (names/groups), labels
 hero=((1010,-600,255),(10,0,-48),62,(),()),front=((640,-250,-30),(20,0,-38),66,(),()),rear=((-640,-430,210),(-20,0,-20),62,(),()),
 turret=((300,-105,-58),(44,0,-64),62,("rotors",),(("Thermal camera (256 x 192, germanium lens)",(78,0,-71),(-1,-1)),("Infrared camera + 850 nm lamp ring",(78,-25,-82),(-1,1)),("Night-vision camera (Sony STARVIS IMX462)",(78,23,-82),(1,1)),("Tilt motor",(50,64,-72),(1,-1)),("Vibration dampers",(60,8,-25),(1,-1)))),
 fibre=((-262,-150,128),(-97,0,8),62,("rotors","Body shell","Battery hatch","Tail rim","Motor phase wires"),(("PLUG THE FIBRE IN HERE: blue LC plug, push until it clicks",(-113,3,33),(1,-1)),("Fibre port on the media converter",(-99,3,38),(1,-1.9)),("Status lights: PWR / LINK / FIBRE",(-88,-8.6,30),(1,-.5)),("5 V power for the converter, to the FIBRE socket below",(-97,-14,18),(1,.55)),("Bend guide: keeps the curve above 11 mm radius",(-158,1,12),(-1,.2)),("Splice: pigtail joins the 500 m spool inside this core",(-36,-2,-40),(1,.55)),("500 m spool of 0.25 mm fibre",(-66,-22,-52),(1,1.1)),("Fibre pays out here",(-120,0,-64),(-1,1)))),
 inside=((150,-270,300),(2,0,18),60,("rotors","Body shell","Battery hatch","GNSS receiver","Tail rim"),(("Video computer",(74,-8,37),(1,-.6)),("Flight controller",(52,-17,23),(1,.3)),("Motor controller",(48,-18,15),(1,1.)),("XT30 battery plug",(25,-30,27),(1,1.3)),("Battery 4S1P, 72 Wh",(-10,-10,53),(-1,-1)),("Media converter, fibre port",(-85,0,38),(-1,-.6)),("Power board",(-80,-20,16),(-1,.9)))),
 explode=((900,-420,300),(0,0,10),50,(),()))
pos,tgt,lens,hide,lab=S[SHOT]
EX={"shell":(0,0,150),"rotors":(0,0,85),"propulsion":(0,0,40),"avionics":(0,0,70),"power":(0,0,105),"fibre":(-75,0,0),"turret":(0,0,-75),"legs":(0,0,-30),"wiring":None}
def smooth(me,ang):
    me.polygons.foreach_set("use_smooth",np.ones(len(me.polygons),bool));me.set_sharp_from_angle(angle=ang)
def mesh(name,v,f,m,off=(0,0,0)):
    key=np.round(v,3);u,inv=np.unique(key,axis=0,return_inverse=True);f=inv.reshape(-1)[f];f=f[(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,0]!=f[:,2])]
    me=bpy.data.meshes.new(name);me.vertices.add(len(u));me.vertices.foreach_set("co",u.astype(np.float32).ravel());me.loops.add(3*len(f));me.loops.foreach_set("vertex_index",f.astype(np.int32).ravel());me.polygons.add(len(f));me.polygons.foreach_set("loop_start",np.arange(0,3*len(f),3,dtype=np.int32));me.update(calc_edges=True);smooth(me,math.radians(32));me.materials.append(mat(m));o=bpy.data.objects.new(name,me);o.location=off;sc.collection.objects.link(o);return o
for n,g,b in A:
    if n in hide or g in hide:continue
    off=(0,0,0)
    if SHOT=="explode":
        off=EX.get(g,(0,0,0))
        if off is None:continue
        if n=="Battery hatch":off=(0,0,200)
        if n in("Hub, upper half","Hub screws"):off=(0,0,26)
    for m,(v,f) in b.items():
        if len(f):mesh(n+"|"+m,v,f,m,off)
# the real power board, straight from the KiCad file
bpy.ops.import_scene.gltf(filepath=ROOT+"/electronics/power_board.glb");imp=list(bpy.context.selected_objects);root=bpy.data.objects.new("PB",None);sc.collection.objects.link(root)
for o in imp:
    if o.parent is None:o.parent=root
root.scale=(1000,)*3;root.rotation_euler=(0,0,math.pi/2);root.location=(-74.5,0,14.05+(70 if SHOT=="explode" else 0))
for x,y in((9.75-26,19.5-26.25),(41-26,19.5-18.5)):    # shielded 4.7 uH inductors (KiCad has no model for them)
    bpy.ops.mesh.primitive_cube_add(size=1);o=bpy.context.object;o.scale=(5.8,5.8,2.7);o.location=(-74.5-y,x,15.65+1.35+(70 if SHOT=="explode" else 0));bv=o.modifiers.new("b","BEVEL");bv.width=.9;bv.segments=3;o.data.materials.append(mat("ferrite"))
# studio
w=bpy.data.worlds.new("w");sc.world=w;w.use_nodes=True;w.node_tree.nodes["Background"].inputs[0].default_value=(.62,.68,.76,1);w.node_tree.nodes["Background"].inputs[1].default_value=.30
def area(loc,size,e,col=(1,1,1),t=(0,0,0)):
    l=bpy.data.lights.new("a","AREA");l.energy=e;l.size=size;l.color=col;o=bpy.data.objects.new("a",l);o.location=loc;o.rotation_euler=(mathutils.Vector(t)-mathutils.Vector(loc)).to_track_quat("-Z","Y").to_euler();sc.collection.objects.link(o)
k=.55;area((500,-700,900),700,3.4e7*k,(1,.97,.93));area((-800,300,600),800,1.7e7*k,(.86,.93,1));area((300,900,250),500,1.2e7*k);area((900,-50,120),420,7e6*k,(.95,.98,1))
d_=mathutils.Vector((tgt[0]-pos[0],tgt[1]-pos[1],0)).normalized();s_=mathutils.Vector((-d_.y,d_.x,0));prof=[(-4000,0),(1500,0)]+[(1500+1600*math.sin(t),1600*(1-math.cos(t))) for t in np.linspace(.1,1.5,16)]+[(3150,9000)]
vs=[];fs=[]
for i,(u,h) in enumerate(prof):
    for q in(-9000,9000):vs.append(tuple(d_*u+s_*q+mathutils.Vector((0,0,h))))
    if i:fs.append((2*i-2,2*i-1,2*i+1,2*i))
me=bpy.data.meshes.new("fl");me.from_pydata(vs,[],fs);me.polygons.foreach_set("use_smooth",[True]*len(fs));fm=bpy.data.materials.new("floor");fm.use_nodes=True;b=fm.node_tree.nodes["Principled BSDF"];b.inputs["Base Color"].default_value=(.12,.13,.15,1);b.inputs["Roughness"].default_value=.5;me.materials.append(fm);o=bpy.data.objects.new("fl",me);o.location=(0,0,-147.2 if SHOT!="explode" else -420);sc.collection.objects.link(o)
cam=bpy.data.cameras.new("c");cam.lens=lens;cam.clip_end=20000;cam.clip_start=1;co=bpy.data.objects.new("c",cam);co.location=pos;co.rotation_euler=(mathutils.Vector(tgt)-mathutils.Vector(pos)).to_track_quat("-Z","Y").to_euler();sc.collection.objects.link(co);sc.camera=co
if SHOT in("hero","rear","turret","fibre","inside"):cam.dof.use_dof=True;cam.dof.focus_distance=(mathutils.Vector(tgt)-mathutils.Vector(pos)).length;cam.dof.aperture_fstop=.022 if SHOT in("hero","rear") else .05
sc.render.engine="CYCLES";sc.cycles.samples=SMP;sc.cycles.use_adaptive_sampling=True;sc.cycles.adaptive_threshold=.05;sc.cycles.use_denoising=True;sc.cycles.max_bounces=5;sc.cycles.transmission_bounces=4;sc.cycles.caustics_refractive=False;sc.cycles.caustics_reflective=False
sc.render.resolution_x=int(1920*SC);sc.render.resolution_y=int(1200*SC);sc.view_settings.view_transform="AgX";sc.view_settings.look="AgX - Medium High Contrast";sc.view_settings.exposure=0.
sc.render.filepath=OUT+SHOT+".png";bpy.ops.render.render(write_still=True)
json.dump([(t,*[c for c in world_to_camera_view(sc,co,mathutils.Vector(p))][:2],d) for t,p,d in lab],open(BUILD+"/lab_"+SHOT+".json","w"));print("RENDERED",SHOT)
