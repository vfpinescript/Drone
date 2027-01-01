#!/usr/bin/env python3
"""Runs on the drone's video computer. Passes MAVLink between the flight controller's UART
and the fibre's Ethernet link, unchanged, and reports link health.

It never invents control packets: if the fibre breaks, the flight controller stops seeing
ground heartbeats and its own failsafe (see cavewren.param) takes over.

  fibre_bridge.py --serial /dev/ttyS3 --baud 921600 --ground 10.0.0.1:14550
"""
import argparse,os,select,socket,sys,termios,time,tty

def open_serial(path,baud):
    fd=os.open(path,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK); tty.setraw(fd)
    a=termios.tcgetattr(fd); a[4]=a[5]=getattr(termios,f"B{baud}"); termios.tcsetattr(fd,termios.TCSANOW,a)
    return fd

def main(argv=None,stop=lambda:False):
    p=argparse.ArgumentParser(); p.add_argument("--serial",required=True); p.add_argument("--baud",type=int,default=921600)
    p.add_argument("--ground",default="10.0.0.1:14550"); p.add_argument("--listen",type=int,default=14551)
    p.add_argument("--stale",type=float,default=1.0,help="seconds of silence before the link is reported lost")
    o=p.parse_args(argv); host,port=o.ground.rsplit(":",1); dest=(host,int(port))
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(("0.0.0.0",o.listen)); s.setblocking(False)
    fd=open_serial(o.serial,o.baud); last=None; up=False; pending=b""
    while not stop():
        r,w,_=select.select([fd,s],[fd] if pending else [],[],0.1); now=time.monotonic()
        if fd in r:
            try: d=os.read(fd,1024)
            except (BlockingIOError,OSError): d=b""
            if d:
                try: s.sendto(d,dest)
                except OSError: pass          # fibre down: keep running, the link may return
        if s in r:
            try: d,src=s.recvfrom(2048)
            except OSError: d,src=b"",None
            if d and src[0]==host:            # only the ground station may send commands
                last=now; pending=(pending+d)[-4096:]
        if pending:
            try: pending=pending[os.write(fd,pending):]
            except BlockingIOError: pass
        ok=last is not None and now-last<o.stale
        if ok!=up: up=ok; print("FIBRE LINK","UP" if up else "LOST",flush=True)
    os.close(fd); s.close()
if __name__=="__main__": sys.exit(main())
