import FreeCAD as App
d=App.openDocument(__import__("os").path.dirname(__import__("os").path.dirname(__import__("os").path.abspath(__file__)))+"/cad/CaveWren.FCStd");o=d.Objects;r=[]
for i in range(len(o)):
    for j in range(i+1,len(o)):
        a,b=o[i].Shape,o[j].Shape
        if a.BoundBox.intersect(b.BoundBox):
            v=a.common(b).Volume
            if v>1:r.append((o[i].Name,o[j].Name,round(v,1)))
print("INTERF",r)
