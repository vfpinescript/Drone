"""Adds callouts to a render. python3 label.py <shot>  (uses the anchor points the renderer projected)"""
import os;ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));BUILD=ROOT+"/cad/build";os.makedirs(BUILD,exist_ok=True)
import json,sys
from PIL import Image,ImageDraw,ImageFont
S=BUILD+"/";n=sys.argv[1];im=Image.open(f"{ROOT}/figures/{n}.png").convert("RGB");W,H=im.size;d=ImageDraw.Draw(im);k=W/1632
F=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",int(21*k))
# label box centre as a fraction of the picture
POS={"fibre":[(.20,.10),(.52,.045),(.66,.13),(.60,.56),(.22,.60),(.83,.62),(.90,.93),(.30,.965)],"turret":[(.60,.20),(.17,.93),(.80,.93),(.90,.45),(.84,.07)],"inside":[(.88,.30),(.90,.55),(.62,.93),(.33,.90),(.52,.07),(.20,.08),(.10,.52)]}[n]
TX={"fibre":["PLUG THE FIBRE IN HERE\nblue LC plug, push until it clicks","Fibre port (metal cage)","Lights: power, link, fibre","5 V power plug,\nmarked FIBRE on the board","Bend guide, pigtail\npresses in from the side","Splice sleeve sits\ninside the hollow core","500 m spool of fibre","Bare fibre runs to the exit tip"],"turret":["Thermal camera","Infrared camera + 8 lamps","Night-vision camera","Tilt motor","Vibration dampers"],"inside":["Video computer","Flight controller","Motor controller","Battery plug (XT30)","Battery, 72 Wh","Fibre port","Power board"]}[n]
L=json.load(open(S+f"lab_{n}.json"))
FIX={"fibre":{4:(.108,.295),6:(.83,.215),7:(.515,.105)}}.get(n,{})      # anchors nudged onto the visible part
for i,(a,b) in FIX.items():L[i][1:3]=[a,b]
B=[]
for (t,x,y,_),p,s in zip(L,POS,TX):
    b=d.multiline_textbbox((0,0),s,font=F,spacing=4);w,h=b[2]-b[0],b[3]-b[1];cx,cy=p[0]*W,p[1]*H;cx=min(W-w/2-24,max(w/2+24,cx));cy=min(H-h/2-20,max(h/2+20,cy));B.append((s,x*W,(1-y)*H,cx,cy,w,h,b))
for i,(s,x,y,cx,cy,w,h,b) in enumerate(B):
    hot=i==0 and n=="fibre" or (n=="inside" and i==5);c=(255,106,31) if hot else (255,255,255);d.line((x,y,cx,cy),fill=(20,22,25),width=int(7*k));d.line((x,y,cx,cy),fill=c,width=int(3*k));r=7*k;d.ellipse((x-r,y-r,x+r,y+r),fill=c,outline=(20,22,25),width=2)
for i,(s,x,y,cx,cy,w,h,b) in enumerate(B):
    hot=i==0 and n=="fibre" or (n=="inside" and i==5);m=12*k;d.rounded_rectangle((cx-w/2-m,cy-h/2-m,cx+w/2+m,cy+h/2+m),6*k,fill=(255,106,31) if hot else (255,255,255));d.multiline_text((cx-w/2-b[0],cy-h/2-b[1]),s,font=F,fill=(22,20,18),spacing=4)
im.save(f"{ROOT}/figures/{n}_labelled.png")
