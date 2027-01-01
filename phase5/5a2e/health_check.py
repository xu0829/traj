import sys,time,subprocess
from pathlib import Path

def fresh(data,now):
    updated,imu,odom=map(float,data.split())
    return 0<=now-updated<2 and all(0<t<=updated and now-t<2 for t in (imu,odom))

def ok():
    state=Path('/run/phase5-health/latest')
    if not fresh(state.read_text(),time.monotonic()):return False
    listing=subprocess.check_output(['docker','top','vins_pi','-eo','pid,comm,args'],timeout=4,text=True)
    procs=[line.split(None,2) for line in listing.splitlines()[1:]]
    return (any(len(p)==3 and p[1]=='bash' and '/start_vins_pi.sh' in p[2] for p in procs)
            and any(len(p)==3 and p[1]=='vins_node' for p in procs)
            and fresh(state.read_text(),time.monotonic()))
if __name__=='__main__':
    try:sys.exit(0 if ok() else 1)
    except (ValueError,OSError,subprocess.SubprocessError):sys.exit(1)
