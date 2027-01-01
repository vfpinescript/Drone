"""XFOIL polars for thin NACA 4-digit sections at the blade's Reynolds numbers."""
import subprocess,itertools,os,tempfile,json
from concurrent.futures import ThreadPoolExecutor
def run(a):
    m,t,Re=a
    d=tempfile.mkdtemp()
    def go(alphas):
        out=f"{d}/p{alphas[0]}_{alphas[1]}.txt"
        cmd=f"PLOP\nG F\n\nNACA {m}4{t:02d}\nPPAR\nN 180\n\n\nOPER\nVISC {Re}\nMACH 0.12\nVPAR\nN 6\n\nITER 120\nPACC\n{out}\n\nASEQ {alphas[0]} {alphas[1]} {alphas[2]}\nPACC\n\nQUIT\n"
        try: subprocess.run(["xfoil"],input=cmd,text=True,capture_output=True,timeout=40,cwd=d,env={**os.environ,"LD_PRELOAD":os.path.abspath("nofpe.so")})
        except subprocess.TimeoutExpired: pass
        r=[]
        if os.path.exists(out):
            for l in open(out).read().splitlines()[12:]:
                f=l.split()
                if len(f)>=7: r.append([m,t,Re,float(f[0]),float(f[1]),float(f[2])])
        return r
    return go((2,13,.5))+go((1.5,-4,-.5))
cases=list(itertools.product([2,4,6,8],[4,6,8,10],[25000,50000,90000,160000]))
with ThreadPoolExecutor(4) as ex: res=sum(ex.map(run,cases),[])
res=[r for r in res if 0.003<r[5]<0.3 and abs(r[4])<2.2]
json.dump(res,open("polars.json","w")); print(len(cases),"cases",len(res),"converged points")
