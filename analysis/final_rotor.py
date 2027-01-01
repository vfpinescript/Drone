import json,torch
from optimise import *
r=[x for x in json.load(open("s2.json")) if x["D"]==16][0]
r["baselines"]={f"stock {D}x{p}":baseline(D,p,r["T"]) for D,p in((13,4.4),(14,4.8),(15,5),(16,5.4))}
json.dump(r,open("chosen_rotor.json","w"),indent=1)
print({k:(round(v,2) if isinstance(v,float) else v) for k,v in r.items() if not isinstance(v,(list,dict))})
for k,v in r["baselines"].items(): print(k,round(v["rpm"]),[round(q,1) for q in v["dBA"]],round(v["Pe"],1),"W")
for n in("c","th","m"): print(n,[round(q,2) for q in r[n]])
