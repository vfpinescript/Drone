"""Loop-back test: a pseudo-terminal plays the flight controller, UDP plays the ground station."""
import io,contextlib,os,pty,random,socket,threading,time,tty,fibre_bridge as fb
def test():
    m,sl=pty.openpty(); tty.setraw(m); g=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); g.bind(("127.0.0.1",0)); g.settimeout(2)
    t=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); t.bind(("127.0.0.1",0)); lp=t.getsockname()[1]; t.close()
    done=False; out=io.StringIO()
    with contextlib.redirect_stdout(out):
        th=threading.Thread(target=fb.main,args=(["--serial",os.ttyname(sl),"--ground",f"127.0.0.1:{g.getsockname()[1]}","--listen",str(lp),"--stale","0.5"],lambda:done)); th.start(); time.sleep(.3)
        tx=random.randbytes(6000); rx=b""
        for i in range(0,6000,200): os.write(m,tx[i:i+200]); rx+=g.recv(2048)
        while len(rx)<6000: rx+=g.recv(2048)
        assert rx==tx,"drone->ground corrupted"
        lat=[]; got=b""; up=random.randbytes(6000)
        for i in range(0,6000,60):
            a=time.perf_counter(); g.sendto(up[i:i+60],("127.0.0.1",lp)); b=b""
            while len(b)<60: b+=os.read(m,60-len(b))
            lat.append(time.perf_counter()-a); got+=b
        assert got==up,"ground->drone corrupted"
        x=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); x.bind(("127.0.0.2",0)); x.sendto(b"intruder",("127.0.0.1",lp)); time.sleep(.2)
        os.set_blocking(m,False)
        try: leak=os.read(m,100)
        except BlockingIOError: leak=b""
        assert leak==b"","accepted a packet from another address"
        time.sleep(.7); g.sendto(b"back",("127.0.0.1",lp)); time.sleep(.3); done=True; th.join()
    assert out.getvalue().split("\n")[:3]==["FIBRE LINK UP","FIBRE LINK LOST","FIBRE LINK UP"],out.getvalue()
    lat.sort(); print("pass: both directions byte-exact, foreign sender rejected, loss+recovery detected; added latency median %.2f ms, worst %.2f ms"%(lat[50]*1e3,lat[-1]*1e3))
if __name__=="__main__": test()
